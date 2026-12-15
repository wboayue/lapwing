//! Mission items: what a ground station's plan asks the vehicle to do, read from and written to
//! `MISSION_ITEM_INT`. See [`MissionItem`].

use mavlink::common::{MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMissionResult, MavMissionType};
use lapwing::FlightRegime;
use thiserror::Error;

#[cfg(test)]
mod tests;

/// `MISSION_ITEM_INT` scales latitude and longitude to integers of 1e-7 degrees.
const DEGREES_E7: f64 = 1e7;

/// `MAV_VTOL_STATE_MC` and `MAV_VTOL_STATE_FW`: the regimes `DO_VTOL_TRANSITION`'s param1 names.
const VTOL_STATE_MC: f32 = 3.0;
const VTOL_STATE_FW: f32 = 4.0;

/// A point on the earth, from a mission item's `x` (latitude) and `y` (longitude).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlobalPoint {
    /// Latitude, north positive; -90 to 90.
    pub latitude_deg: f64,
    /// Longitude, east positive; -180 to 180.
    pub longitude_deg: f64,
}

/// What a mission item's altitude is measured from: its `frame`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AltitudeFrame {
    /// Above home, the flight controller's arming point (`MAV_FRAME_GLOBAL_RELATIVE_ALT`, what
    /// QGC's Plan view sends).
    AboveHome,
    /// Above mean sea level (`MAV_FRAME_GLOBAL`).
    AboveMeanSeaLevel,
}

/// A mission item's altitude, from its `z`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Altitude {
    /// Height, up positive, in meters above `frame`'s datum.
    pub up_m: f32,
    /// What it is measured from.
    pub frame: AltitudeFrame,
}

/// What `DO_CHANGE_SPEED` changes: its param1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpeedKind {
    /// Airspeed (0).
    Air,
    /// Ground speed (1): what QGC's Plan view sends for a multirotor.
    Ground,
    /// Climb rate (2).
    Climb,
    /// Descent rate (3).
    Descent,
}

/// One step of a mission: the commands this vehicle flies, each read from a `MISSION_ITEM_INT`
/// by [`MissionItem::from_mavlink`] and written back by [`MissionItem::to_mavlink`].
///
/// Positions stay on the earth, as the ground station sent them; the mission service places
/// them in the flight controller's local frame when it flies them, and resolves
/// [`AltitudeFrame::AboveHome`] against the home of that flight. A heading is `None` when the
/// item leaves it to guidance (param4 NaN). `autocontinue` is ignored: every item continues
/// once done, as ArduPilot does.
///
/// | Command | Item | Params read |
/// |---|---|---|
/// | `NAV_TAKEOFF` | [`Takeoff`](Self::Takeoff) | 4 heading, x/y (0, 0: where it is), z |
/// | `NAV_WAYPOINT` | [`Waypoint`](Self::Waypoint) | 1 hold, 2 acceptance radius (0: default), 4 heading, x/y, z |
/// | `NAV_LAND` | [`Land`](Self::Land) | 4 heading, x/y (0, 0: where it is), z |
/// | `NAV_RETURN_TO_LAUNCH` | [`ReturnToLaunch`](Self::ReturnToLaunch) | none |
/// | `DO_CHANGE_SPEED` | [`ChangeSpeed`](Self::ChangeSpeed) | 1 kind, 2 speed (negative: unchanged) |
/// | `NAV_VTOL_TAKEOFF` | [`VtolTakeoff`](Self::VtolTakeoff) | 4 heading, x/y (0, 0: where it is), z |
/// | `NAV_VTOL_LAND` | [`VtolLand`](Self::VtolLand) | 4 heading, x/y (0, 0: where it is), z |
/// | `DO_VTOL_TRANSITION` | [`Transition`](Self::Transition) | 1 state (3 copter, 4 plane) |
/// | `DO_LAND_START` | [`LandStart`](Self::LandStart) | none |
///
/// Any other command is [`ItemError::Unsupported`]. A positioned item (all but return to
/// launch, change speed, transition, and land start) needs a global frame with a relative or
/// mean-sea-level altitude (`GLOBAL`, `GLOBAL_RELATIVE_ALT`, or their `_INT` forms); terrain and
/// local frames are [`ItemError::UnsupportedFrame`].
///
/// # Examples
///
/// ```
/// use lapwing_mavlink::mavlink::common::{MISSION_ITEM_INT_DATA, MavCmd, MavFrame};
/// use lapwing_mavlink::mission::{AltitudeFrame, MissionItem};
///
/// let data = MISSION_ITEM_INT_DATA {
///     command: MavCmd::MAV_CMD_NAV_WAYPOINT,
///     frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
///     x: 348_843_890,
///     y: -1_204_035_000,
///     z: 20.0,
///     param4: f32::NAN,
///     ..Default::default()
/// };
/// let item = MissionItem::from_mavlink(&data)?;
/// let MissionItem::Waypoint { at, altitude, .. } = item else { unreachable!() };
/// assert_eq!(at.latitude_deg, 34.884389);
/// assert_eq!(altitude.frame, AltitudeFrame::AboveHome);
/// assert_eq!(item.to_mavlink(0).x, data.x);
/// # Ok::<(), lapwing_mavlink::mission::ItemError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MissionItem {
    /// Climb to `altitude` over `at`, or where the vehicle is.
    Takeoff {
        /// Where to climb; `None` climbs where the vehicle is.
        at: Option<GlobalPoint>,
        /// How high to climb.
        altitude: Altitude,
        /// Heading to hold, in degrees from north.
        heading_deg: Option<f32>,
    },
    /// Fly to `at` and `altitude`, then hold there `hold_s` before the next item.
    Waypoint {
        /// Where to fly.
        at: GlobalPoint,
        /// At what altitude.
        altitude: Altitude,
        /// How long to hold on the waypoint once reached, in seconds.
        hold_s: f32,
        /// How close counts as reached, in meters; `None` for the mission service's default.
        acceptance_radius_m: Option<f32>,
        /// Heading to hold, in degrees from north.
        heading_deg: Option<f32>,
    },
    /// Land at `at`, or where the vehicle is.
    Land {
        /// Where to land; `None` lands where the vehicle is.
        at: Option<GlobalPoint>,
        /// The ground's altitude there, as the ground station gave it; the vehicle descends until
        /// it touches down, wherever that is.
        altitude: Altitude,
        /// Heading to hold, in degrees from north.
        heading_deg: Option<f32>,
    },
    /// Fly home and land there.
    ReturnToLaunch,
    /// Change a speed for the items after it.
    ChangeSpeed {
        /// Which speed.
        kind: SpeedKind,
        /// The new speed, in m/s; `None` leaves it unchanged.
        speed_mps: Option<f32>,
    },
    /// A VTOL's takeoff: climb in copter to `altitude` over `at`, or where the vehicle is.
    VtolTakeoff {
        /// Where to climb; `None` climbs where the vehicle is.
        at: Option<GlobalPoint>,
        /// How high to climb.
        altitude: Altitude,
        /// Heading to hold, in degrees from north.
        heading_deg: Option<f32>,
    },
    /// A VTOL's landing, in copter, at `at` or where the vehicle is.
    VtolLand {
        /// Where to land; `None` lands where the vehicle is.
        at: Option<GlobalPoint>,
        /// The ground's altitude there, as the ground station gave it; the vehicle descends until
        /// it touches down, wherever that is.
        altitude: Altitude,
        /// Heading to hold, in degrees from north.
        heading_deg: Option<f32>,
    },
    /// Transition a VTOL to a regime.
    Transition(FlightRegime),
    /// Marks where a landing sequence starts (QGC's VTOL landing pattern begins with one);
    /// flying past it does nothing.
    LandStart,
}

/// Why a `MISSION_ITEM_INT` isn't a [`MissionItem`]: [`result`](Self::result) is the
/// `MISSION_ACK` that rejects the mission for it.
#[derive(Debug, Clone, Copy, PartialEq, Error)]
pub enum ItemError {
    /// The command isn't one this vehicle flies.
    #[error("unsupported command {0:?}")]
    Unsupported(MavCmd),
    /// The frame isn't a global one with a relative or mean-sea-level altitude.
    #[error("unsupported frame {0:?}")]
    UnsupportedFrame(MavFrame),
    /// A field is out of range: `param` 1 to 4 are param1 to param4, 5 to 7 are x, y, z.
    #[error("invalid param{param}: {reason}")]
    InvalidParam {
        /// Which field, numbered as `MAV_MISSION_INVALID_PARAM1` to `7` number them.
        param: u8,
        /// What is wrong with it.
        reason: &'static str,
    },
}

impl ItemError {
    /// The `MAV_MISSION_RESULT` a ground station shows for it.
    pub fn result(&self) -> MavMissionResult {
        use MavMissionResult as R;
        match self {
            ItemError::Unsupported(_) => R::MAV_MISSION_UNSUPPORTED,
            ItemError::UnsupportedFrame(_) => R::MAV_MISSION_UNSUPPORTED_FRAME,
            ItemError::InvalidParam { param, .. } => match param {
                1 => R::MAV_MISSION_INVALID_PARAM1,
                2 => R::MAV_MISSION_INVALID_PARAM2,
                3 => R::MAV_MISSION_INVALID_PARAM3,
                4 => R::MAV_MISSION_INVALID_PARAM4,
                5 => R::MAV_MISSION_INVALID_PARAM5_X,
                6 => R::MAV_MISSION_INVALID_PARAM6_Y,
                _ => R::MAV_MISSION_INVALID_PARAM7,
            },
        }
    }
}

impl MissionItem {
    /// The item `data` holds; see [`MissionItem`] for each command's params.
    ///
    /// # Errors
    ///
    /// [`ItemError`] for a command this vehicle doesn't fly, a frame it can't place, or a field
    /// out of range.
    pub fn from_mavlink(data: &MISSION_ITEM_INT_DATA) -> Result<Self, ItemError> {
        use MavCmd as C;
        let item = match data.command {
            C::MAV_CMD_NAV_TAKEOFF => MissionItem::Takeoff {
                at: optional_point(data)?,
                altitude: altitude(data)?,
                heading_deg: heading(data.param4),
            },
            C::MAV_CMD_NAV_WAYPOINT => MissionItem::Waypoint {
                at: optional_point(data)?.ok_or(ItemError::InvalidParam {
                    param: 5,
                    reason: "a waypoint needs a position",
                })?,
                altitude: altitude(data)?,
                hold_s: hold(data.param1)?,
                acceptance_radius_m: (data.param2 > 0.0 && data.param2.is_finite())
                    .then_some(data.param2),
                heading_deg: heading(data.param4),
            },
            C::MAV_CMD_NAV_LAND => MissionItem::Land {
                at: optional_point(data)?,
                altitude: altitude(data)?,
                heading_deg: heading(data.param4),
            },
            C::MAV_CMD_NAV_RETURN_TO_LAUNCH => MissionItem::ReturnToLaunch,
            C::MAV_CMD_DO_CHANGE_SPEED => MissionItem::ChangeSpeed {
                kind: speed_kind(data.param1)?,
                speed_mps: speed(data.param2)?,
            },
            C::MAV_CMD_NAV_VTOL_TAKEOFF => MissionItem::VtolTakeoff {
                at: optional_point(data)?,
                altitude: altitude(data)?,
                heading_deg: heading(data.param4),
            },
            C::MAV_CMD_NAV_VTOL_LAND => MissionItem::VtolLand {
                at: optional_point(data)?,
                altitude: altitude(data)?,
                heading_deg: heading(data.param4),
            },
            C::MAV_CMD_DO_VTOL_TRANSITION => MissionItem::Transition(regime(data.param1)?),
            C::MAV_CMD_DO_LAND_START => MissionItem::LandStart,
            command => return Err(ItemError::Unsupported(command)),
        };
        Ok(item)
    }

    /// The item as `MISSION_ITEM_INT` number `seq` of a `MISSION` plan, for a ground station
    /// reading the plan back: what [`from_mavlink`](Self::from_mavlink) reads it from, in the
    /// non-`_INT` global frames QGC sends. Targets are 0; the sender sets them.
    pub fn to_mavlink(&self, seq: u16) -> MISSION_ITEM_INT_DATA {
        use MavCmd as C;
        let mut data = MISSION_ITEM_INT_DATA {
            seq,
            frame: MavFrame::MAV_FRAME_MISSION,
            autocontinue: 1,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            ..Default::default()
        };
        match *self {
            MissionItem::Takeoff {
                at,
                altitude,
                heading_deg,
            } => {
                data.command = C::MAV_CMD_NAV_TAKEOFF;
                place(&mut data, at, altitude);
                data.param4 = heading_deg.unwrap_or(f32::NAN);
            }
            MissionItem::Waypoint {
                at,
                altitude,
                hold_s,
                acceptance_radius_m,
                heading_deg,
            } => {
                data.command = C::MAV_CMD_NAV_WAYPOINT;
                place(&mut data, Some(at), altitude);
                data.param1 = hold_s;
                data.param2 = acceptance_radius_m.unwrap_or(0.0);
                data.param4 = heading_deg.unwrap_or(f32::NAN);
            }
            MissionItem::Land {
                at,
                altitude,
                heading_deg,
            } => {
                data.command = C::MAV_CMD_NAV_LAND;
                place(&mut data, at, altitude);
                data.param4 = heading_deg.unwrap_or(f32::NAN);
            }
            MissionItem::ReturnToLaunch => data.command = C::MAV_CMD_NAV_RETURN_TO_LAUNCH,
            MissionItem::ChangeSpeed { kind, speed_mps } => {
                data.command = C::MAV_CMD_DO_CHANGE_SPEED;
                data.param1 = match kind {
                    SpeedKind::Air => 0.0,
                    SpeedKind::Ground => 1.0,
                    SpeedKind::Climb => 2.0,
                    SpeedKind::Descent => 3.0,
                };
                data.param2 = speed_mps.unwrap_or(-1.0);
            }
            MissionItem::VtolTakeoff {
                at,
                altitude,
                heading_deg,
            } => {
                data.command = C::MAV_CMD_NAV_VTOL_TAKEOFF;
                place(&mut data, at, altitude);
                data.param4 = heading_deg.unwrap_or(f32::NAN);
            }
            MissionItem::VtolLand {
                at,
                altitude,
                heading_deg,
            } => {
                data.command = C::MAV_CMD_NAV_VTOL_LAND;
                place(&mut data, at, altitude);
                data.param4 = heading_deg.unwrap_or(f32::NAN);
            }
            MissionItem::Transition(regime) => {
                data.command = C::MAV_CMD_DO_VTOL_TRANSITION;
                // `from_mavlink` reads only copter and plane: every other regime is wing-borne.
                data.param1 = match regime {
                    FlightRegime::Copter => VTOL_STATE_MC,
                    _ => VTOL_STATE_FW,
                };
            }
            MissionItem::LandStart => data.command = C::MAV_CMD_DO_LAND_START,
        }
        data
    }
}

/// The position in `data`'s `x` and `y`; `None` for (0, 0), which means where the vehicle is.
fn optional_point(data: &MISSION_ITEM_INT_DATA) -> Result<Option<GlobalPoint>, ItemError> {
    if data.x == 0 && data.y == 0 {
        return Ok(None);
    }
    let latitude_deg = f64::from(data.x) / DEGREES_E7;
    let longitude_deg = f64::from(data.y) / DEGREES_E7;
    if latitude_deg.abs() > 90.0 {
        return Err(ItemError::InvalidParam {
            param: 5,
            reason: "latitude beyond ±90°",
        });
    }
    if longitude_deg.abs() > 180.0 {
        return Err(ItemError::InvalidParam {
            param: 6,
            reason: "longitude beyond ±180°",
        });
    }
    Ok(Some(GlobalPoint {
        latitude_deg,
        longitude_deg,
    }))
}

/// The altitude in `data`'s `z`, measured as its frame says.
fn altitude(data: &MISSION_ITEM_INT_DATA) -> Result<Altitude, ItemError> {
    let frame = altitude_frame(data.frame)?;
    if !data.z.is_finite() {
        return Err(ItemError::InvalidParam {
            param: 7,
            reason: "altitude not finite",
        });
    }
    Ok(Altitude {
        up_m: data.z,
        frame,
    })
}

/// What a positioned item's `frame` measures altitude from. The `_INT` frames are deprecated
/// synonyms that older senders still use.
#[allow(deprecated)]
fn altitude_frame(frame: MavFrame) -> Result<AltitudeFrame, ItemError> {
    use MavFrame as F;
    match frame {
        F::MAV_FRAME_GLOBAL_RELATIVE_ALT | F::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT => {
            Ok(AltitudeFrame::AboveHome)
        }
        F::MAV_FRAME_GLOBAL | F::MAV_FRAME_GLOBAL_INT => Ok(AltitudeFrame::AboveMeanSeaLevel),
        frame => Err(ItemError::UnsupportedFrame(frame)),
    }
}

/// Writes `at` (0, 0 for `None`) and `altitude` into `data`, in the non-`_INT` global frames.
fn place(data: &mut MISSION_ITEM_INT_DATA, at: Option<GlobalPoint>, altitude: Altitude) {
    if let Some(at) = at {
        // In range by construction (±90°, ±180°), so the scaled degrees fit an `i32`.
        data.x = (at.latitude_deg * DEGREES_E7).round() as i32;
        data.y = (at.longitude_deg * DEGREES_E7).round() as i32;
    }
    data.z = altitude.up_m;
    data.frame = match altitude.frame {
        AltitudeFrame::AboveHome => MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        AltitudeFrame::AboveMeanSeaLevel => MavFrame::MAV_FRAME_GLOBAL,
    };
}

/// A heading param, in degrees: NaN leaves the heading to guidance.
fn heading(param: f32) -> Option<f32> {
    param.is_finite().then_some(param)
}

/// A waypoint's hold time, param1, in seconds.
fn hold(param: f32) -> Result<f32, ItemError> {
    if param >= 0.0 && param.is_finite() {
        Ok(param)
    } else {
        Err(ItemError::InvalidParam {
            param: 1,
            reason: "hold time negative or not finite",
        })
    }
}

/// `DO_CHANGE_SPEED`'s param1.
fn speed_kind(param: f32) -> Result<SpeedKind, ItemError> {
    match param {
        0.0 => Ok(SpeedKind::Air),
        1.0 => Ok(SpeedKind::Ground),
        2.0 => Ok(SpeedKind::Climb),
        3.0 => Ok(SpeedKind::Descent),
        _ => Err(ItemError::InvalidParam {
            param: 1,
            reason: "speed type not 0 to 3",
        }),
    }
}

/// `DO_CHANGE_SPEED`'s param2, in m/s: negative (-1, -2) leaves the speed unchanged.
fn speed(param: f32) -> Result<Option<f32>, ItemError> {
    if !param.is_finite() {
        return Err(ItemError::InvalidParam {
            param: 2,
            reason: "speed not finite",
        });
    }
    Ok((param >= 0.0).then_some(param))
}

/// `DO_VTOL_TRANSITION`'s param1, a `MAV_VTOL_STATE`.
fn regime(param: f32) -> Result<FlightRegime, ItemError> {
    match param {
        VTOL_STATE_MC => Ok(FlightRegime::Copter),
        VTOL_STATE_FW => Ok(FlightRegime::Plane),
        _ => Err(ItemError::InvalidParam {
            param: 1,
            reason: "VTOL state not 3 (copter) or 4 (plane)",
        }),
    }
}
