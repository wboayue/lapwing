//! How the flight controller presents itself to a ground station: the heartbeat, and the answers
//! QGC's connect sequence waits for. See [`ConnectService`].

use std::time::{Duration, Instant};

use lapwing_link::lapwing::ControlMode;
use mavlink::common::*;
use mavlink::{MavHeader, MessageData};

use crate::encode;
use crate::interval::Interval;
use crate::outbox::Outbox;

#[cfg(test)]
mod tests;

/// Sends `HEARTBEAT` for the flight controller and answers, without it, what a ground station
/// asks while connecting:
///
/// - `HEARTBEAT` every `heartbeat_interval`, the first as soon as the flight controller
///   appears. The caller polls only while the flight controller is alive.
/// - `COMMAND_LONG`: `REQUEST_MESSAGE` for `AUTOPILOT_VERSION` is acked, then answered. Any
///   other request is left to the caller ([`on_command_long`](Self::on_command_long) returns
///   `false`): `COMPONENT_METADATA` to the
///   [`MetadataService`](crate::metadata::MetadataService) when the bridge serves param
///   metadata, and what no service handles acked `UNSUPPORTED`.
#[derive(Debug)]
pub(crate) struct ConnectService {
    vehicle_type: MavType,
    heartbeat: Interval,
}

impl ConnectService {
    /// Reports `vehicle_type` in heartbeats sent every `heartbeat_interval`.
    pub(crate) fn new(vehicle_type: MavType, heartbeat_interval: Duration) -> Self {
        Self {
            vehicle_type,
            heartbeat: Interval::new(heartbeat_interval),
        }
    }

    /// The flight controller appeared (or came back) at `now`: show the ground station at once.
    pub(crate) fn fc_appeared(&mut self, now: Instant, _out: &mut Outbox) {
        self.heartbeat.start(now);
    }

    /// Sends the heartbeat if due at `now`, reporting `armed` and `mode`.
    pub(crate) fn poll(&mut self, now: Instant, armed: bool, mode: ControlMode, out: &mut Outbox) {
        if self.heartbeat.due(now) {
            out.to_gcs
                .push(MavMessage::HEARTBEAT(lapwing_mavlink::heartbeat(
                    self.vehicle_type,
                    armed,
                    mode,
                )));
        }
    }

    /// Answers a `COMMAND_LONG` from `sender` requesting a message this service serves: acks it,
    /// then sends the message. Returns whether it did.
    pub(crate) fn on_command_long(
        &self,
        sender: &MavHeader,
        data: &COMMAND_LONG_DATA,
        out: &mut Outbox,
    ) -> bool {
        let Some(answer) = self.requested_message(data) else {
            return false;
        };
        let ack = encode::command_ack(sender, data.command, MavResult::MAV_RESULT_ACCEPTED);
        out.to_gcs.push(MavMessage::COMMAND_ACK(ack));
        out.to_gcs.push(answer);
        true
    }

    /// The message a `REQUEST_MESSAGE` asks for, if this service serves it; `None` for any other
    /// command.
    fn requested_message(&self, data: &COMMAND_LONG_DATA) -> Option<MavMessage> {
        if data.command != MavCmd::MAV_CMD_REQUEST_MESSAGE {
            return None;
        }
        // `param1` carries the message id as a float.
        (data.param1 == AUTOPILOT_VERSION_DATA::ID as f32)
            .then(|| MavMessage::AUTOPILOT_VERSION(encode::autopilot_version()))
    }
}
