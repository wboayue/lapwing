//! Hardware in the loop (HIL): the flight controller's firmware flies a simulated vehicle over
//! the link. The host sends each tick's sensor readings ([`Uplink::Sensors`](crate::Uplink::Sensors)) and gets the
//! motor commands back ([`Downlink::Actuators`](crate::Downlink::Actuators)); the board runs its own flight loop and
//! estimator on them, so its timing, link, and estimator are tested before it flies.
//!
//! The two sides run in lockstep, the host's frames clocking the board: the board steps once per
//! [`HilSensors`] frame, on the frame's `dt`, and answers it with one [`HilActuators`] carrying
//! the same `seq`; the host applies those to the simulator and reads the next frame from it
//! ([`HilPlant`]). Each tick then sees exactly one IMU reading, as on a board, however slowly
//! the simulator answers. Why the host clocks it, not the board:
//! [simulators](https://github.com/wboayue/lapwing/blob/main/docs/architecture/simulators.md#hardware-in-the-loop).
//!
//! On the board, [`HilLink::wire`] adds the HIL messages to an [`FcLink`](crate::fc::FcLink)'s
//! poller and publisher and returns [`LinkSensors`], the board's [`Sensors`].
//!
//! # Examples
//!
//! A board and a host over a loopback link, one tick:
//!
//! ```
//! use core::time::Duration;
//!
//! use lapwing_link::fc::{FcLink, FcLinkConfig};
//! use lapwing_link::hil::{HilLink, HilPlant};
//! use lapwing_link::lapwing::estimation::synthetic::SensorModel;
//! use lapwing_link::lapwing::testing::NullVehicle;
//! use lapwing_link::loopback::Loopback;
//! use lapwing_link::{Downlink, MAX_FRAME_LEN, RecvMessage, SendMessage, Uplink};
//!
//! let loopback = Loopback::<16>::new();
//! let (mut host, board) = loopback.split();
//! let (rx, tx) = board.into_halves();
//! let mut fc_link = FcLink::<16, 8>::new();
//! let mut hil = HilLink::new();
//! let (poller, publisher, _commander) = fc_link.wire_linked(rx, tx, FcLinkConfig::default());
//! let (mut poller, _publisher, sensors) = hil.wire(poller, publisher);
//!
//! // The host reads the simulator and sends the first frame.
//! let mut plant = HilPlant::new(NullVehicle::new(), SensorModel::default());
//! let tick = Duration::from_millis(4);
//! let mut buf = [0u8; MAX_FRAME_LEN];
//! host.send_message(&Uplink::Sensors(plant.read(tick)), &mut buf).unwrap();
//!
//! // The board steps once it has a frame, on the frame's `dt`.
//! # let mut params = lapwing_link::lapwing::stabilizers::copter::CopterStabilizer::new(
//! #     Default::default(),
//! # );
//! poller.poll(&mut params).unwrap();
//! assert_eq!(sensors.pending_dt(), Some(tick));
//! ```

use core::sync::atomic::{AtomicU32, Ordering};
use core::time::Duration;

use heapless::spsc::{Consumer, Queue};
use lapwing::estimation::synthetic::SensorModel;
use lapwing::estimation::{SensorFrame, Sensors};
use lapwing::{ActuatorCommand, Vehicle, VehicleState};
use serde::{Deserialize, Serialize};

use crate::fc::FcPoller;
use crate::publisher::LinkPublisher;
use crate::{LinkRx, LinkTx};

#[cfg(test)]
mod tests;

/// One tick's sensor readings, host to board: [`Uplink::Sensors`](crate::Uplink::Sensors).
///
/// # Examples
///
/// ```
/// use core::time::Duration;
/// use lapwing_link::hil::HilSensors;
/// use lapwing_link::{MAX_FRAME_LEN, Message, Uplink};
///
/// let sensors = Uplink::Sensors(HilSensors {
///     seq: 7,
///     dt: Duration::from_millis(4),
///     frame: Default::default(),
/// });
/// let mut frame = [0u8; MAX_FRAME_LEN];
/// let len = sensors.encode(&mut frame).unwrap();
/// assert_eq!(Uplink::decode(&mut frame[..len]), Ok(sensors));
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct HilSensors {
    /// The frame's number, one more than the last frame's; the board's answer echoes it.
    pub seq: u32,
    /// The time the readings cover, since the previous frame's: the board steps on it.
    pub dt: Duration,
    /// The readings, in the [`SensorFrame` frame contract](SensorFrame#frame-contract).
    pub frame: SensorFrame,
}

/// One tick's motor and servo commands, board to host:
/// [`Downlink::Actuators`](crate::Downlink::Actuators).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct HilActuators {
    /// The `seq` of the [`HilSensors`] the tick flew on.
    pub seq: u32,
    /// What the mixer commanded: [`ActuatorCommand::default`] on a disarmed tick.
    pub actuators: ActuatorCommand,
}

/// Size of the sensor frame queue (holding one fewer): lockstep keeps one frame in flight, and
/// a host resending after a lost answer a second.
const SENSOR_QUEUE: usize = 4;

/// Storage for the board's HIL wiring: the sensor frames the router queues for [`LinkSensors`],
/// and the `seq` of the frame the latest tick flew on, which the publisher echoes. Borrowed by
/// [`wire`](Self::wire), as an [`FcLink`](crate::fc::FcLink) is.
pub struct HilLink {
    frames: Queue<HilSensors, SENSOR_QUEUE>,
    /// Written by [`LinkSensors`], read by the publisher; an atomic so the board can hold both
    /// in `'static` storage. Both run on the flight loop's task: `Relaxed` suffices.
    flown_seq: AtomicU32,
}

impl HilLink {
    /// An empty queue.
    pub const fn new() -> Self {
        Self {
            frames: Queue::new(),
            flown_seq: AtomicU32::new(0),
        }
    }

    /// Adds HIL to a wired [`FcLink`](crate::fc::FcLink): `poller` queues each
    /// [`Uplink::Sensors`](crate::Uplink::Sensors) for the returned [`LinkSensors`], and
    /// `publisher` answers each tick with a [`Downlink::Actuators`](crate::Downlink::Actuators)
    /// before its other messages. Fly the loop on `Fused<LinkSensors, _>` and step it only when
    /// [`LinkSensors::pending_dt`] has a frame.
    pub fn wire<'a, R: LinkRx, T: LinkTx>(
        &'a mut self,
        poller: FcPoller<'a, R>,
        publisher: LinkPublisher<'a, T>,
    ) -> (FcPoller<'a, R>, LinkPublisher<'a, T>, LinkSensors<'a>) {
        let (to_sensors, frames) = self.frames.split();
        let flown_seq = &self.flown_seq;
        (
            poller.with_sensors(to_sensors),
            publisher.with_actuators(flown_seq),
            LinkSensors { frames, flown_seq },
        )
    }
}

impl Default for HilLink {
    fn default() -> Self {
        Self::new()
    }
}

/// Shortest step the board takes on a frame: a zero step panics guidance and the stabilizer on
/// an armed tick, so a frame with less (a host's prime frame, a broken host) is flown on this.
/// Under any loop rate HIL runs at.
pub const MIN_STEP_DT: Duration = Duration::from_millis(1);

/// Longest step the board takes on a frame: a step this long already winds every integrator by
/// 25 ticks' worth; more is a broken host. The SITL runner resyncs past the same 100 ms.
pub const MAX_STEP_DT: Duration = Duration::from_millis(100);

/// The board's [`Sensors`] under HIL: the host's frames, one per tick, oldest first. Each frame
/// waiting is flown once, as sent: a host resends after a lost answer by reading a new frame
/// ([`HilPlant::read`]), never by sending a frame again, which would fly it twice.
pub struct LinkSensors<'a> {
    frames: Consumer<'a, HilSensors>,
    flown_seq: &'a AtomicU32,
}

impl LinkSensors<'_> {
    /// The `dt` of the next frame, if one is waiting: the board steps on it, and doesn't step
    /// without one. Held within [`MIN_STEP_DT`] and [`MAX_STEP_DT`], so no frame's `dt` can
    /// stop the loop or wind it up.
    pub fn pending_dt(&self) -> Option<Duration> {
        self.frames
            .peek()
            .map(|sensors| sensors.dt.clamp(MIN_STEP_DT, MAX_STEP_DT))
    }
}

impl Sensors for LinkSensors<'_> {
    /// The oldest waiting frame's readings; its `seq` is what this tick's
    /// [`HilActuators`] echo. With none waiting, no readings (every field `None`), and the
    /// echo keeps the last `seq`, which the host ignores. `dt` is unused: the frame's own
    /// [`dt`](HilSensors::dt) is the tick's.
    fn sample(&mut self, _dt: Duration) -> SensorFrame {
        let Some(sensors) = self.frames.dequeue() else {
            return SensorFrame::default();
        };
        self.flown_seq.store(sensors.seq, Ordering::Relaxed);
        sensors.frame
    }
}

/// The host's side of HIL: a simulated [`Vehicle`] read through a [`SensorModel`], in the same
/// order as [`Sensed`](lapwing::Sensed): the board's answer is actuated, then the vehicle is
/// read `dt` later into the next frame.
///
/// A host that hears no answer (a frame or its answer lost, the board restarting) sends a new
/// [`read`](Self::read), never the same frame again: the new frame has the next `seq`, so the
/// board flies each frame once, and a late answer to the old frame no longer matches and is
/// ignored.
///
/// # Examples
///
/// ```
/// use core::time::Duration;
/// use lapwing_link::hil::{HilActuators, HilPlant};
/// use lapwing_link::lapwing::estimation::synthetic::SensorModel;
/// use lapwing_link::lapwing::testing::NullVehicle;
///
/// let mut plant = HilPlant::new(NullVehicle::new(), SensorModel::default());
/// let tick = Duration::from_millis(4);
/// let first = plant.read(tick);
///
/// // The board's answer to it: applied, and the next frame read.
/// assert!(plant.actuate(&HilActuators { seq: first.seq, ..Default::default() }));
/// assert_eq!(plant.read(tick).seq, first.seq + 1);
///
/// // An answer to an older frame is stale: ignored.
/// assert!(!plant.actuate(&HilActuators { seq: first.seq, ..Default::default() }));
/// ```
pub struct HilPlant<V> {
    vehicle: V,
    sensors: SensorModel,
    /// The `seq` of the last frame read; the next is one more.
    seq: u32,
    /// The vehicle's state at the last read.
    truth: VehicleState,
}

impl<V: Vehicle> HilPlant<V> {
    /// Reads `vehicle` through `sensors`. The first frame is `seq` 1.
    pub fn new(vehicle: V, sensors: SensorModel) -> Self {
        Self {
            vehicle,
            sensors,
            seq: 0,
            truth: VehicleState::default(),
        }
    }

    /// The vehicle's state `dt` after the last read, through the sensor model, as the next
    /// frame to send. `dt` zero reads the vehicle as it is, as a flight loop's prime does.
    pub fn read(&mut self, dt: Duration) -> HilSensors {
        self.truth = self.vehicle.state(dt);
        self.seq = self.seq.wrapping_add(1);
        HilSensors {
            seq: self.seq,
            dt,
            frame: self.sensors.sample(dt, &self.truth),
        }
    }

    /// Applies the board's answer if it answers the last frame read; `false`, applying nothing,
    /// if it answers an older one (late, after the host read a new frame).
    pub fn actuate(&mut self, answer: &HilActuators) -> bool {
        if answer.seq != self.seq {
            return false;
        }
        self.vehicle.actuate(&answer.actuators);
        true
    }

    /// The simulated vehicle.
    pub fn vehicle(&self) -> &V {
        &self.vehicle
    }

    /// The vehicle's true state at the last [`read`](Self::read), to compare the board's
    /// estimate with; [`VehicleState::default`] before the first.
    pub fn truth(&self) -> &VehicleState {
        &self.truth
    }
}

/// When a HIL host sends its next frame: as soon as the board answered the last one, but on a
/// grid of `period`s, so frames average no more than one a period (the board's real loop rate,
/// kept when the simulator keeps up); and when no answer came within `answer_timeout`, a new
/// frame anyway (read anew: [`HilPlant`] never resends one).
///
/// Times are the host's own clock since it started. A send a little late keeps the grid, so the
/// next can follow it sooner than a period, but never at the same instant; a host a period or
/// more behind (a slow simulator) restarts the grid from that send, rather than bursting to
/// catch up.
///
/// # Examples
///
/// ```
/// use core::time::Duration;
/// use lapwing_link::hil::{HilPacer, Pace};
///
/// let ms = Duration::from_millis;
/// let mut pacer = HilPacer::new(ms(4), ms(100));
/// assert_eq!(pacer.poll(ms(0)), Pace::Send); // the first frame
/// assert_eq!(pacer.poll(ms(1)), Pace::Wait); // its answer hasn't come
/// pacer.answered();
/// assert_eq!(pacer.poll(ms(2)), Pace::Wait); // answered, but 4 ms haven't passed
/// assert_eq!(pacer.poll(ms(4)), Pace::Send);
/// assert_eq!(pacer.poll(ms(104)), Pace::Resend); // no answer in 100 ms
/// ```
#[derive(Debug, Clone)]
pub struct HilPacer {
    period: Duration,
    answer_timeout: Duration,
    /// The earliest the next frame may go.
    next_due: Duration,
    /// When the last frame went, and whether its answer is still awaited; `None` before the
    /// first.
    last_sent: Option<Duration>,
    awaiting: bool,
    sent: u32,
    resends: u32,
}

/// What a HIL host does now: [`HilPacer::poll`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pace {
    /// Nothing yet: the answer hasn't come, or the period hasn't passed.
    Wait,
    /// Read and send the next frame.
    Send,
    /// No answer within the timeout: read and send a new frame anyway.
    Resend,
}

impl HilPacer {
    /// Sends at most once per `period`, and again after `answer_timeout` without an answer.
    pub fn new(period: Duration, answer_timeout: Duration) -> Self {
        Self {
            period,
            answer_timeout,
            next_due: Duration::ZERO,
            last_sent: None,
            awaiting: false,
            sent: 0,
            resends: 0,
        }
    }

    /// Whether to send a frame at `now`; [`Pace::Send`] and [`Pace::Resend`] count it sent.
    pub fn poll(&mut self, now: Duration) -> Pace {
        let pace = match self.last_sent {
            None => Pace::Send,
            Some(sent) if self.awaiting => {
                if now.saturating_sub(sent) >= self.answer_timeout {
                    Pace::Resend
                } else {
                    Pace::Wait
                }
            }
            Some(_) if now >= self.next_due => Pace::Send,
            Some(_) => Pace::Wait,
        };
        if pace != Pace::Wait {
            // On pace, the cadence holds (a send a little late still leaves the next due on
            // the grid); a period or more behind, the grid restarts from this send, so no two
            // sends go at once.
            let on_grid = self.next_due.saturating_add(self.period);
            self.next_due = if now >= on_grid {
                now.saturating_add(self.period)
            } else {
                on_grid
            };
            self.last_sent = Some(now);
            self.awaiting = true;
            self.sent = self.sent.saturating_add(1);
            if pace == Pace::Resend {
                self.resends = self.resends.saturating_add(1);
            }
        }
        pace
    }

    /// The board answered the last frame sent ([`HilPlant::actuate`] returned `true`).
    pub fn answered(&mut self) {
        self.awaiting = false;
    }

    /// Frames sent, resends included.
    pub fn sent(&self) -> u32 {
        self.sent
    }

    /// Frames sent because the last one's answer didn't come in time.
    pub fn resends(&self) -> u32 {
        self.resends
    }
}

/// What a HIL host does with a message: the host stands where the board would on the
/// companion's link, relaying it, while keeping the sensor frames and answers between itself
/// and the board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HilRoute {
    /// The board's answer to a frame: applied to the simulator ([`HilPlant::actuate`]), never
    /// relayed (the companion flies nothing from it).
    Answer,
    /// The board's tick record: recorded beside the truth of the frame it answered, and
    /// relayed to the companion.
    Record,
    /// Relayed to the other side unchanged.
    Relay,
    /// Dropped: sensor frames come only from the host, so a companion's is never relayed.
    Drop,
}

/// Routes a message from the board ([`HilRoute`]).
///
/// ```
/// use lapwing_link::Downlink;
/// use lapwing_link::hil::{HilRoute, route_from_board};
///
/// let state = Downlink::State(Default::default());
/// assert_eq!(route_from_board(&state), HilRoute::Relay);
/// ```
pub fn route_from_board(message: &crate::Downlink) -> HilRoute {
    use crate::Downlink;
    match message {
        Downlink::Actuators(_) => HilRoute::Answer,
        Downlink::Record(_) => HilRoute::Record,
        Downlink::Heartbeat { .. }
        | Downlink::State(_)
        | Downlink::Output(_)
        | Downlink::Param(_)
        | Downlink::Status(_)
        | Downlink::Autotune(_)
        | Downlink::Diagnostics(_) => HilRoute::Relay,
    }
}

/// Routes a message from the companion ([`HilRoute`]).
///
/// ```
/// use lapwing_link::{Control, Uplink};
/// use lapwing_link::hil::{HilRoute, route_from_companion};
///
/// let arm = Uplink::Control(Control::Arm(true));
/// assert_eq!(route_from_companion(&arm), HilRoute::Relay);
/// ```
pub fn route_from_companion(message: &crate::Uplink) -> HilRoute {
    use crate::Uplink;
    match message {
        Uplink::Sensors(_) => HilRoute::Drop,
        Uplink::Control(_) | Uplink::Param(_) | Uplink::Autotune(_) | Uplink::Diagnostics(_) => {
            HilRoute::Relay
        }
    }
}
