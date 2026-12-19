//! The companion link on the USB port (#155): a CDC-ACM serial device on OTG_FS (PA11/PA12)
//! carrying the link's frames, as `/dev/ttyACM0` on a Linux companion or `/dev/cu.usbmodem*` on
//! a Mac.
//!
//! The flight task touches USB only to take the board off the bus right before a requested
//! restart (`reboot::restart`). Otherwise it sends and receives whole frames through the link
//! crate's [`FrameQueues`]; [`serve`], one RTIC task below the flight task, does the I/O: it
//! answers the host, cuts what the host writes into frames for the flight task, and writes the
//! frames the flight task queued, awaiting the USB driver, whose interrupt wakes it. The three
//! run concurrently within the task: the USB stack's halves share state that isn't `Send`, so
//! they can't be split across RTIC tasks. CDC ignores the host's baud rate: the bus runs at
//! full speed (12 Mbit/s), and the frame rate is the limit, except for one baud rate: a host
//! that opens the port at [`TOUCH_BAUD`] and closes it asks for the DFU bootloader
//! ([`BOOTLOADER_TOUCH`]).

use core::future::{Future, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::peripheral::DWT;

use embassy_futures::join::join3;
use embassy_stm32::peripherals::{PA11, PA12, USB_OTG_FS};
use embassy_stm32::usb::{self, Driver, InterruptHandler};
use embassy_stm32::{Peri, bind_interrupts};
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, UsbDevice};
use lapwing_link::stream::{FrameQueues, StreamIn, StreamOut};

use crate::sensors::TaskStats;

bind_interrupts!(struct Irqs {
    OTG_FS => InterruptHandler<USB_OTG_FS>;
});

/// The USB driver on OTG_FS.
type UsbDriver<'d> = Driver<'d, USB_OTG_FS>;

/// Uplink frames the flight task hasn't polled yet (a queue of 8 holds 7). The flight task
/// polls every tick and decodes up to `FcLinkConfig::max_frames_per_poll` (8) each time; the
/// companion sends a few frames per tick at most (heartbeat 5 Hz, sticks or setpoints at the
/// ground station's rate).
pub const RX_FRAMES: usize = 8;
/// Downlink frames waiting for the bus (a queue of 16 holds 15): one tick sends at most a
/// heartbeat, a state, an output, a record, two param replies, a status text, and an autotune
/// or diagnostics answer, and the bus drains the queue within a tick or two (State 87 B at
/// 50 Hz, Output 17 B with it, Heartbeat 27 B at 5 Hz, Record up to 343 B at 10 Hz).
pub const TX_FRAMES: usize = 16;

/// The flight task's frame queues to and from the USB tasks.
pub type LinkQueues = FrameQueues<RX_FRAMES, TX_FRAMES>;

/// The baud rate whose close asks for the DFU bootloader, the "1200-baud touch" Arduino's
/// `arduino-cli` uses to reset a board into its bootloader. Unlike a link request, it needs no
/// protocol: a host on another `PROTOCOL_VERSION` than the firmware, whose frames the board
/// drops, can still reflash it.
pub const TOUCH_BAUD: u32 = 1200;

/// Set when a host closed the port (DTR cleared) at [`TOUCH_BAUD`]; the flight task takes it
/// and restarts into the DFU bootloader unless armed, as it does for the link's request.
pub static BOOTLOADER_TOUCH: AtomicBool = AtomicBool::new(false);

/// The USB task's polls, its longest, for the diagnostics' task row. It runs when the USB
/// interrupt or its own 1 ms timer wakes it, so it has no rate to keep.
pub static STATS: TaskStats = TaskStats::new();

/// Full-speed bulk packet size, the most a CDC data packet carries.
const MAX_PACKET_LEN: usize = 64;

/// pid.codes' test VID/PID, for private use on the bench, as ark-fpv-discovery enumerates.
const USB_VID: u16 = 0x1209;
const USB_PID: u16 = 0x0001;

/// Buffers the USB stack borrows for as long as the device runs: [`UsbLink::serve`]'s own, so
/// they live in its task's future.
struct UsbBuffers<'d> {
    /// OUT endpoint FIFO, large enough for every OUT endpoint's max packet.
    ep_out: [u8; 256],
    config_descriptor: [u8; 256],
    bos_descriptor: [u8; 256],
    control: [u8; 64],
    cdc: State<'d>,
}

impl UsbBuffers<'_> {
    /// Zeroed buffers.
    fn new() -> Self {
        Self {
            ep_out: [0; 256],
            config_descriptor: [0; 256],
            bos_descriptor: [0; 256],
            control: [0; 64],
            cdc: State::new(),
        }
    }
}

/// The USB peripheral and its pins.
pub struct UsbPins {
    pub otg: Peri<'static, USB_OTG_FS>,
    pub dp: Peri<'static, PA12>,
    pub dm: Peri<'static, PA11>,
}

/// The link over USB: the peripheral and the I/O task's ends of the frame queues.
pub struct UsbLink {
    pub pins: UsbPins,
    /// Where received bytes go, to come out as frames at the flight task.
    pub input: StreamIn<'static>,
    /// The frames the flight task queued, to write.
    pub output: StreamOut<'static>,
}

impl UsbLink {
    /// Brings up the CDC-ACM device on OTG_FS and serves the link on it for as long as the
    /// board runs. The OTG_FS interrupt runs at whatever NVIC priority it was given before this.
    ///
    /// Each poll is timed into [`STATS`]: a run is one poll, whatever woke it.
    pub async fn serve(&mut self) -> ! {
        let mut buffers = UsbBuffers::new();
        let (mut device, mut tx, mut rx) = build(&mut self.pins, &mut buffers);
        let mut io = pin!(join3(
            device.run(),
            receive(&mut rx, &mut self.input),
            send(&mut tx, &mut self.output),
        ));
        poll_fn(|cx| {
            let start = DWT::cycle_count();
            let poll = io.as_mut().poll(cx);
            STATS.run(start, true);
            poll
        })
        .await
        .0
    }
}

/// The CDC-ACM device on OTG_FS: the device, and the class's sending and receiving halves.
///
/// VBUS sensing is on: the board wires VBUS to PA9 (ArduPilot `hwdef/ARK_FPV/common.inc`), and
/// a board powered from its battery must see the cable come and go to reconnect.
fn build<'d>(
    pins: &'d mut UsbPins,
    buffers: &'d mut UsbBuffers<'d>,
) -> (
    UsbDevice<'d, UsbDriver<'d>>,
    Sender<'d, UsbDriver<'d>>,
    Receiver<'d, UsbDriver<'d>>,
) {
    let UsbBuffers {
        ep_out,
        config_descriptor,
        bos_descriptor,
        control,
        cdc,
    } = buffers;
    let mut driver_config = usb::Config::default();
    driver_config.vbus_detection = true;
    let driver = Driver::new_fs(
        pins.otg.reborrow(),
        Irqs,
        pins.dp.reborrow(),
        pins.dm.reborrow(),
        ep_out,
        driver_config,
    );

    let mut config = embassy_usb::Config::new(USB_VID, USB_PID);
    config.manufacturer = Some("Lapwing");
    config.product = Some("ARK FPV");
    // It flies on its battery, the cable plugged or not.
    config.self_powered = true;

    let mut builder = Builder::new(
        driver,
        config,
        config_descriptor,
        bos_descriptor,
        &mut [], // no Microsoft OS descriptors
        control,
    );
    let class = CdcAcmClass::new(&mut builder, cdc, MAX_PACKET_LEN as u16);
    let (tx, rx) = class.split();
    (builder.build(), tx, rx)
}

/// Feeds what the host writes into `input`, a packet at a time, across every connection. Each
/// connection starts a new frame, so a frame the host was cut off in the middle of costs only
/// that frame.
async fn receive<'d>(rx: &mut Receiver<'d, UsbDriver<'d>>, input: &mut StreamIn<'_>) -> ! {
    let mut packet = [0u8; MAX_PACKET_LEN];
    loop {
        rx.wait_connection().await;
        input.reset();
        // Until the host goes away (unplugged, or a bus reset).
        while let Ok(len) = rx.read_packet(&mut packet).await {
            input.receive(&packet[..len]);
        }
    }
}

/// How long `send` waits before looking again when there's nothing to write, or nobody to read
/// it: the downlink's added latency.
const POLL_MS: u64 = 1;
/// How long one frame's write may take before `send` gives up on it: far longer than the host
/// takes to read a frame (at most 6 packets, polled every 1 ms frame) while it reads at all.
const WRITE_TIMEOUT_MS: u64 = 50;

/// Writes the frames the flight task queued on `output` to the host, oldest first, while a host
/// program has the port open (DTR set: the bridge opening it sets DTR, closing it clears it).
/// With the port closed, or the cable out, frames are dropped as they queue: they'd be stale by
/// the time anyone reads them, and the queue stays free for the next connection's frames.
///
/// A host that stops reading leaves a write waiting forever (it no longer polls the endpoint),
/// so each frame's write gives up after [`WRITE_TIMEOUT_MS`]; that frame is dropped, and its
/// packets already in the endpoint's FIFO reach the next reader as a broken first frame, which
/// fails its CRC.
///
/// It also watches for the bootloader touch: DTR falling while the host's baud rate is
/// [`TOUCH_BAUD`] sets [`BOOTLOADER_TOUCH`].
async fn send<'d>(tx: &mut Sender<'d, UsbDriver<'d>>, output: &mut StreamOut<'_>) -> ! {
    let mut was_open = false;
    loop {
        tx.wait_connection().await;
        loop {
            let open = tx.dtr();
            if was_open && !open && tx.line_coding().data_rate() == TOUCH_BAUD {
                BOOTLOADER_TOUCH.store(true, Ordering::Relaxed);
            }
            was_open = open;
            if !open {
                output.clear();
                Timer::after_millis(POLL_MS).await;
                continue;
            }
            let Some(frame) = output.peek() else {
                Timer::after_millis(POLL_MS).await;
                continue;
            };
            let written = with_timeout(
                Duration::from_millis(WRITE_TIMEOUT_MS),
                write_frame(tx, frame),
            )
            .await;
            output.pop();
            // The host went away (unplugged, or a bus reset): wait for it to come back.
            if let Ok(Err(_)) = written {
                break;
            }
        }
    }
}

/// Writes `frame` in full-speed packets. A transfer whose last packet is full doesn't end until
/// a short one, so a frame of a whole number of packets is followed by a zero-length packet,
/// which hands it to the host at once.
async fn write_frame<'d>(
    tx: &mut Sender<'d, UsbDriver<'d>>,
    frame: &[u8],
) -> Result<(), EndpointError> {
    for packet in frame.chunks(MAX_PACKET_LEN) {
        tx.write_packet(packet).await?;
    }
    if frame.len().is_multiple_of(MAX_PACKET_LEN) {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}
