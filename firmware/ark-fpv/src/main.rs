//! Lapwing firmware for the ARK FPV (STM32H743).
//!
//! Runs the core `FlightLoop` at [`LOOP_RATE_HZ`], paced by the IMU: its data-ready interrupt
//! reads each sample, and every [`IMU_SAMPLES_PER_TICK`]th spawns a tick on their mean
//! ([`imu`]). Async tasks read the barometer ([`baro`]) and magnetometer ([`mag`]) over I2C
//! and the GNSS receiver ([`gnss`]) over a UART, with DMA; each tick takes every sensor's newest
//! reading ([`sensors`]). The motors are a
//! placeholder ([`stub`]).
//! With `link-native` (the
//! default) a companion flies it over the USB port ([`usb`]): a `FailsafeCommander` flies the
//! link's commands while they're fresh and holds otherwise, inside an `EstimatorFailsafe` that
//! refuses an arm the estimate can't support and lands or descends on a lost position or
//! height, inside a `CrashDisarm` that disarms a copter that stays far off its attitude
//! setpoint, leaning and still, for 2 s (upside down after a crash), or tips while lifting off;
//! telemetry goes out over the link, params are served between ticks, and every frame
//! of an armed tick goes to a flight log on the microSD card too (`sd_log`, not under `hil`).
//! Around them an `AutotuneHold` holds where the vehicle is while the copter autotune, which
//! the link starts and stops, runs between ticks ([`serve_autotune`]), each overrun telling it
//! of a stall; it tells the `EstimatorFailsafe` what it flies, so a hold on a lost position or
//! height lands or descends, and a lost link ends it.
//! Without it, the stub `HoldCommander` flies alone with no telemetry. With `hil` the board flies a
//! simulated vehicle instead: a host sends each tick's sensor readings over the link and the
//! board answers with its motor commands, stepping once per frame on the frame's `dt` (each IMU
//! sample polls the link for one; [`lapwing_link::hil`]). RTIC schedules the tasks;
//! `embassy-stm32` drives the hardware, without the Embassy executor
//! ([board runtime](https://github.com/wboayue/lapwing/blob/main/docs/architecture/flight-loop.md#board-runtime)).
//! Board setup (clocks, LEDs) comes from
//! [ark-fpv-discovery](https://github.com/wboayue/ark-fpv-discovery); the memory map
//! (`memory.x`) is in the [spec sheet](https://github.com/wboayue/lapwing/blob/main/docs/hardware/ark-fpv.md).
//!
//! | Task            | Trigger                       | Prio | Role                                            |
//! |-----------------|-------------------------------|------|-------------------------------------------------|
//! | `imu_ready`     | IMU data ready (EXTI2), 1 kHz | 3    | read the IMU; spawn a tick every 4th sample (`hil`: every sample) |
//! | `flight_step`   | spawned by `imu_ready`        | 2    | one `FlightLoop` tick; the autotune between ticks |
//! | `baro_task`     | every 20 ms                   | 1    | baro over I2C2, DMA1; restart a stuck bus       |
//! | `mag_task`      | every 20 ms                   | 1    | mag over I2C4, BDMA; restart a stuck bus        |
//! | `gnss_task`     | each solution, 200 ms         | 1    | GNSS over USART1, DMA1; set up at each boot     |
//! | `imu_watchdog`  | every 10 ms                   | 1    | restart the IMU if it stopped reading           |
//! | `heartbeat`     | every 1 s                     | 1    | toggle green; blue = on rate, red = off; rates  |
//! | `usb_link`      | USB interrupt, 1 ms           | 1    | the link's frames over USB (`link-native`)      |
//! | `restart_board` | spawned by a reboot request   | 1    | the restart, once the reply is out ([`reboot`]) |
//! | `param_save`    | spawned by a save or erase    | 1    | the params' flash record ([`param_store`])      |
//! | `log_writer`    | runs whenever nothing else does | 0  | the flight log onto the microSD card, blocking (`link-native`, not `hil`; `sd_log`) |
//!
//! Driver interrupts (DMA, I2C, USART1, SDMMC2, embassy-time's TIM12, OTG_FS) run at [`DRIVER_IRQ_PRIORITY`], the
//! same level as `imu_ready` and above the other tasks: their handlers are short and only wake
//! whoever awaits them.
//!
//! At boot, before the first tick, the params kept in flash replace the defaults; a save
//! requested over the link writes them there ([`param_store`]). The board's rotation in the
//! airframe, `SENS_BOARD_ROT`, turns every IMU and magnetometer reading from the board's axes
//! into the airframe's; it is read at the first tick, so a new value flies from the next boot
//! (`lapwing::estimation::mount::Mounted`). The magnetometer's calibration, the `MAG_` params
//! (defaulting to `lapwing_drivers::boards::ark_fpv::MAG_CALIBRATION`), applies before the
//! rotation, from the next tick it is set.
//!
//! A panic or a processor fault is recorded for the next boot's crash report, then restarts the
//! board; within [`crash::SETTLE_S`] of boot (an IMU that doesn't start) it stops with red lit
//! alone instead ([`crash`]). A reboot request into DFU ends in the ROM bootloader, entered first
//! thing at the next boot ([`reboot`]).

#![no_std]
#![no_main]

mod backup;
mod baro;
mod crash;
#[cfg(feature = "link-native")]
mod diagnostics;
mod gnss;
mod i2c_recovery;
mod imu;
mod mag;
mod param_store;
mod reboot;
#[cfg(all(feature = "link-native", not(feature = "hil")))]
mod sd_log;
mod sensors;
mod stages;
mod stub;
#[cfg(feature = "link-native")]
mod usb;

use core::mem::MaybeUninit;
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::time::Duration;

use cortex_m::peripheral::DWT;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::pac;

use rtic_monotonics::systick::prelude::*;

use lapwing::estimation::Fused;
use lapwing::estimation::fusion_nav::FusionNav;
use lapwing::{
    ComposedVehicle, FlightLoop,
    guidance::copter::{CopterGuidance, CopterGuidanceConfig},
    mixers::TableMixer,
    stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig},
};

#[cfg(feature = "link-native")]
use lapwing::Guidance;
#[cfg(feature = "link-native")]
use lapwing::commanders::{
    AutotuneHold, AutotuneHoldConfig, CrashCheckConfig, CrashDisarm, EstimatorFailsafe,
    EstimatorFailsafeConfig, FailsafeCommander, FailsafeConfig, HoldCommander,
};
#[cfg(feature = "link-native")]
use lapwing::estimation::Estimator;
#[cfg(feature = "hil")]
use lapwing::estimation::fusion_nav::FusionNavConfig;
#[cfg(not(feature = "hil"))]
use lapwing::estimation::mount::Mounted;
#[cfg(feature = "hil")]
use lapwing::estimation::synthetic::DEFAULT_BARO_NOISE_M;
#[cfg(feature = "link-native")]
use lapwing::tuning::ProbeBuffer;
#[cfg(feature = "link-native")]
use lapwing::tuning::autotune::{Autotune, Envelope, StagePlan};
#[cfg(not(feature = "hil"))]
use lapwing_drivers::boards::ark_fpv;
#[cfg(feature = "link-native")]
use lapwing_link::autotune;
#[cfg(feature = "link-native")]
use lapwing_link::commander::LinkCommander;
#[cfg(feature = "link-native")]
use lapwing_link::fc::{FcLink, FcLinkConfig, FcPoller};
#[cfg(feature = "hil")]
use lapwing_link::hil::{HilLink, LinkSensors};
#[cfg(feature = "link-native")]
use lapwing_link::publisher::{LinkPublisher, LinkPublisherConfig};
#[cfg(feature = "link-native")]
use lapwing_link::stream::{QueueRx, QueueTx};
#[cfg(feature = "link-native")]
use usb::UsbLink;

use heapless::spsc::{Producer, Queue};
use imu::{Imu, ImuPins};
use lapwing::estimation::{BaroSample, ImuSample, MagSample};
use lapwing_drivers::SamplePeriod;
use sensors::{BARO_QUEUE, BoardSensors, GNSS_QUEUE, GnssArrival, IMU_QUEUE, MAG_QUEUE};
use stages::{PartTimed, StageStats, Timed};
use stub::NullActuator;

#[cfg(all(feature = "bench-armed", feature = "link-native"))]
compile_error!(
    "bench-armed arms the stub commander, which link-native replaces; build without the link \
     (`just fw-build bench-armed`), or arm from the ground station"
);
#[cfg(all(feature = "bench-overrun", feature = "hil"))]
compile_error!(
    "bench-overrun forces overruns, which hil doesn't count (the host's frames pace its ticks); \
     build it on link-native (`just fw-build bench-overrun`)"
);

systick_monotonic!(Mono, 1_000);

/// Core clock; SysTick runs from it.
const SYS_CLOCK_HZ: u32 = 400_000_000;
/// NVIC priority of embassy-stm32's interrupts: one level above `flight_step` (RTIC priority
/// `p` is NVIC level `16 - p` on the H743's 4 priority bits, so `flight_step` runs at P14).
/// Embassy's default is P0, the highest; keeping P0 to P12 free leaves room above the drivers
/// for hard timing such as DShot (#135).
const DRIVER_IRQ_PRIORITY: Priority = Priority::P13;
/// IMU samples averaged into each tick.
const IMU_SAMPLES_PER_TICK: u16 = 4;
/// Flight loop rate: the IMU's rate over [`IMU_SAMPLES_PER_TICK`].
const LOOP_RATE_HZ: u32 = imu::ODR.hz() / IMU_SAMPLES_PER_TICK as u32;
const _: () = assert!(
    imu::ODR.hz().is_multiple_of(IMU_SAMPLES_PER_TICK as u32),
    "the loop rate must divide the IMU's rate"
);
/// The tick's nominal period. The real one runs on the IMU's clock: [`SamplePeriod`] measures it
/// for `dt`.
const TICK: Duration = Duration::from_micros(1_000_000 / LOOP_RATE_HZ as u64);
/// How far a tick's interval may stray from [`TICK`] and still count toward the period
/// estimate, as a fraction: past the IMU's clock error, short of a dropped tick's double.
const TICK_PERIOD_TOLERANCE: f32 = 0.05;
/// Ticks the period estimate averages over: about a second.
const TICK_PERIOD_SMOOTHING_TICKS: f32 = LOOP_RATE_HZ as f32;
/// Ticks per heartbeat second that still count as on-rate: the IMU's clock against the MCU's,
/// plus phase slack. The bench board's IMU runs about 0.6% fast (1,006 samples a second,
/// #130); ±2% leaves room for another part's clock. Lost ticks are counted apart
/// ([`OVERRUNS`]), not by this band.
const ON_RATE_TICKS: core::ops::RangeInclusive<u32> =
    LOOP_RATE_HZ * 98 / 100..=LOOP_RATE_HZ * 102 / 100;
/// DWT cycles per µs: the core clock's.
const CYCLES_PER_US: u32 = SYS_CLOCK_HZ / 1_000_000;

/// Flight loop ticks since boot; `heartbeat` checks the rate from its per-second delta.
static TICKS: AtomicU32 = AtomicU32::new(0);
/// Ticks dropped because the last was still running when the IMU's next mean came; any in a
/// heartbeat window shows red.
static OVERRUNS: AtomicU32 = AtomicU32::new(0);
/// How long the IMU may go without a read before `imu_watchdog` restarts it, in ms: 10 of its
/// 1 kHz samples, two and a half ticks. Shorter than a vehicle takes to tip over; long enough
/// that interrupt latency never trips it.
const IMU_STALL_MS: u32 = 10;
/// Checks `imu_watchdog` skips after a restart: 100 ms for the chip to start sampling again,
/// past the gyro's start-up time of tens of ms.
const IMU_RESTART_GRACE_CHECKS: u32 = 10;
/// IMU restarts after its data ready stopped (`imu_watchdog`, [`Imu::restart`]).
static IMU_RESTARTS: AtomicU32 = AtomicU32::new(0);
/// Set by `imu_watchdog` when [`IMU_STALL_MS`] passed with no IMU read; `imu_ready`, pended,
/// restarts it.
static IMU_STALLED: AtomicBool = AtomicBool::new(false);
/// IMU reads since boot, and those SPI failed.
static IMU_READS: AtomicU32 = AtomicU32::new(0);
static IMU_ERRORS: AtomicU32 = AtomicU32::new(0);
/// DWT cycle count when the IMU read that completed the current tick's sample began.
// Under `hil` the host's frames, not IMU samples, start the ticks.
#[cfg_attr(feature = "hil", allow(dead_code))]
static TICK_SAMPLE_CYCLES: AtomicU32 = AtomicU32::new(0);
/// The longest from that read to the end of its tick, in DWT cycles: the IMU read, the spawn,
/// and the `FlightLoop` step (#322); [`stages`] splits it.
static MAX_TICK_CYCLES: AtomicU32 = AtomicU32::new(0);
/// The longest IMU read, in DWT cycles.
static MAX_IMU_CYCLES: AtomicU32 = AtomicU32::new(0);
/// Ticks and IMU reads in the heartbeat's last second.
static TICKS_LAST_SECOND: AtomicU32 = AtomicU32::new(0);
static IMU_READS_LAST_SECOND: AtomicU32 = AtomicU32::new(0);
/// The heartbeat's period, in ms.
const HEARTBEAT_PERIOD_MS: u32 = 1_000;
/// The heartbeat's runs, its longest, and its late wakes.
static HEARTBEAT_STATS: sensors::TaskStats = sensors::TaskStats::new();
/// When `bench-crash` crashes, in heartbeat seconds after boot: settled, so the crash restarts
/// the board.
#[cfg(feature = "bench-crash")]
const BENCH_CRASH_S: u32 = 15;

/// The companion's commands while fresh, a position hold while not (and from boot until the
/// first frame arrives), armed only on an estimate that supports it, disarmed on a crash, and
/// around them the hold an autotune flies from, judged by the estimator failsafe inside it
/// (`Commander::flown_instead`): the SITL examples' nesting.
#[cfg(feature = "link-native")]
type Commander = AutotuneHold<
    CrashDisarm<EstimatorFailsafe<FailsafeCommander<LinkCommander<'static>, HoldCommander>>>,
>;
#[cfg(not(feature = "link-native"))]
type Commander = stub::HoldCommander;

#[cfg(all(feature = "link-native", not(feature = "hil")))]
type Telemetry =
    LinkPublisher<'static, QueueTx<'static>, lapwing_link::flight_log::LogProducer<'static>>;
#[cfg(feature = "hil")]
type Telemetry = LinkPublisher<'static, QueueTx<'static>>;
#[cfg(not(feature = "link-native"))]
type Telemetry = ();

/// Reads the link between ticks; nothing without it.
#[cfg(feature = "link-native")]
type Poller = FcPoller<'static, QueueRx<'static>>;
#[cfg(not(feature = "link-native"))]
type Poller = ();

/// The autotune's supervisor, which the link starts and stops ([`serve_autotune`]); nothing
/// without the link.
#[cfg(feature = "link-native")]
type Tuner = &'static mut Autotune;
#[cfg(not(feature = "link-native"))]
type Tuner = ();

/// How many of the integrated fit's rows a tick runs while an autotune fits a noisy window:
/// about 0.5 ms of the M7 at 0.35 µs a row, inside the 1.7 ms the armed loop leaves idle at its
/// peak, so a noisy axis fits in about 16 s (docs/findings/ark-fpv-autotune-timing.md).
#[cfg(feature = "link-native")]
const AUTOTUNE_FIT_ROWS_PER_TICK: usize = 1_400;
/// Frequency-grid walks the angle design runs an update: one walks in about 1.4 ms on the M7,
/// where the whole design (18 walks, 24.6 ms) overruns six ticks
/// (docs/findings/ark-fpv-autotune-timing.md).
#[cfg(feature = "link-native")]
const AUTOTUNE_WALKS_PER_UPDATE: usize = 1;

/// Where the estimator's readings come from: the board's sensors, turned by the board's
/// rotation in the airframe (`SENS_BOARD_ROT`), or under `hil` the host's frames over the link,
/// already in the simulated airframe's axes.
#[cfg(not(feature = "hil"))]
type Source = Mounted<BoardSensors>;
#[cfg(feature = "hil")]
type Source = LinkSensors<'static>;

/// What `hil` adds to the link's wiring: the frames' reader. Nothing otherwise.
#[cfg(feature = "hil")]
type HilSource = LinkSensors<'static>;
#[cfg(not(feature = "hil"))]
type HilSource = ();

/// The estimate and the telemetry are [`Timed`], and the estimator's update [`PartTimed`], for
/// the tick's stages ([`stages`]).
type Flight = FlightLoop<
    Commander,
    ComposedVehicle<Timed<Fused<Source, PartTimed>>, NullActuator>,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    Timed<Telemetry>,
>;

/// Param requests and replies the link queues (holding one fewer), as the SITL examples size
/// them.
#[cfg(feature = "link-native")]
type BoardLink = FcLink<32, 16>;

/// What the link borrows for as long as the board runs: an RTIC `init` local, so `'static`.
/// Empty without `link-native`.
#[cfg(feature = "link-native")]
struct LinkStorage {
    fc_link: BoardLink,
    queues: usb::LinkQueues,
    #[cfg(feature = "hil")]
    hil: HilLink,
    /// The flight log's ring and buffers: no log under `hil`.
    #[cfg(not(feature = "hil"))]
    log: sd_log::Storage,
    /// What the autotune's probes record into, lent to the flight loop; written in place
    /// ([`wire_autotune`]): `ProbeBuffer::new` isn't all zeros, so a `static` built from it would
    /// keep its 37 KB in flash as initialized data.
    probes: MaybeUninit<ProbeBuffer>,
    /// The autotune's supervisor, written in place ([`wire_autotune`]).
    autotune: MaybeUninit<Autotune>,
}
#[cfg(not(feature = "link-native"))]
struct LinkStorage;

impl LinkStorage {
    const fn new() -> Self {
        #[cfg(feature = "link-native")]
        return Self {
            fc_link: FcLink::new(),
            queues: usb::LinkQueues::new(),
            #[cfg(feature = "hil")]
            hil: HilLink::new(),
            #[cfg(not(feature = "hil"))]
            log: sd_log::Storage::new(),
            probes: MaybeUninit::uninit(),
            autotune: MaybeUninit::uninit(),
        };
        #[cfg(not(feature = "link-native"))]
        return Self;
    }
}

/// Without `link-native` there is no USB link. RTIC builds every task whatever its `cfg`, so the
/// USB task needs this to compile; it's never spawned.
#[cfg(not(feature = "link-native"))]
struct UsbLink;

#[cfg(not(feature = "link-native"))]
impl UsbLink {
    async fn serve(&mut self) {}
}

/// The flight log's writer: the microSD card's (`link-native`, not `hil`).
#[cfg(all(feature = "link-native", not(feature = "hil")))]
type LogWriter = sd_log::SdLog;

/// No log without the link's publisher, or under `hil`. RTIC builds every task whatever its
/// `cfg`, so the writer's task needs this to compile; it's never spawned.
#[cfg(not(all(feature = "link-native", not(feature = "hil"))))]
struct LogWriter;

#[cfg(not(all(feature = "link-native", not(feature = "hil"))))]
impl LogWriter {
    async fn run(self) {}
}

/// How often a `Downlink::Record` goes out: 10 Hz, the target for #155.
#[cfg(all(feature = "link-native", not(feature = "hil")))]
const RECORD_INTERVAL: Duration = Duration::from_millis(100);
/// Under `hil`, every step: the host records each tick's estimate beside the truth it answered.
#[cfg(feature = "hil")]
const RECORD_INTERVAL: Duration = Duration::ZERO;

#[rtic::app(device = embassy_stm32::pac, peripherals = false, dispatchers = [FDCAN1_IT0, FDCAN2_IT0])]
mod app {
    use super::*;

    // Status LED indices into `Local::leds` — ARK FPV pins PE3/PE4/PE5, active-low.
    const LED_RED: usize = 0;
    const LED_GREEN: usize = 1;
    const LED_BLUE: usize = 2;

    #[shared]
    struct Shared {
        /// The param store: the flight task starts its jobs, `param_save` carries them out.
        /// In `init`'s `store_slot`, as `flight` is.
        store: &'static mut param_store::Store,
    }

    #[local]
    struct Local {
        /// In `init`'s `flight_slot`: RTIC moves `Local` by value, and a `Flight` inside it
        /// would be copied through `init`'s stack frame.
        flight: &'static mut Flight,
        poller: Poller,
        autotune: Tuner,
        usb_link: UsbLink,
        leds: [Output<'static>; 3],
        imu: Imu,
        imu_samples: Producer<'static, ImuSample>,
        tick_period: SamplePeriod,
        baro: baro::Baro,
        mag: mag::Mag,
        gnss: gnss::Gnss,
        param_flash: param_store::BoardFlash,
        /// `param_save`'s buffers: the record it writes, and the payload's copy; at boot, the
        /// two sectors read.
        record: &'static mut param_store::Record,
        scratch: &'static mut param_store::Record,
        /// The flight log's writer, taken by its task; `None` with no log to write.
        log_writer: Option<LogWriter>,
    }

    #[init(local = [
        flight_slot: MaybeUninit<Flight> = MaybeUninit::uninit(),
        store_slot: MaybeUninit<param_store::Store> = MaybeUninit::uninit(),
        payload_slot: param_store::Payload = [0; lapwing_drivers::flash_store::MAX_PAYLOAD_BYTES],
        record_slot: param_store::Record = [0; lapwing_drivers::flash_store::MAX_RECORD_BYTES],
        scratch_slot: param_store::Record = [0; lapwing_drivers::flash_store::MAX_RECORD_BYTES],
        link_storage: LinkStorage = LinkStorage::new(),
        imu_queue: Queue<ImuSample, IMU_QUEUE> = Queue::new(),
        baro_queue: Queue<BaroSample, BARO_QUEUE> = Queue::new(),
        mag_queue: Queue<MagSample, MAG_QUEUE> = Queue::new(),
        gnss_queue: Queue<GnssArrival, GNSS_QUEUE> = Queue::new(),
        gnss_ring: gnss::RingBuffer = [0; gnss::RING_BYTES],
        // In AXI SRAM, which DMA1 reaches; the mag's is in SRAM4 (`mag::take_bus_buffer`).
        baro_bus: baro::BusBuffer = [0; lapwing_drivers::bmp3xx::BUS_BUFFER_BYTES],
    ])]
    fn init(cx: init::Context) -> (Shared, Local) {
        let mut core = cx.core;
        // Before any setup: the ROM bootloader expects the chip as reset leaves it.
        reboot::enter_bootloader_if_requested(&mut core.SYST, &mut core.NVIC, &mut core.SCB);
        // Before `embassy_stm32::init`, which can reset the backup domain the records are in.
        crash::load();
        // Code runs from flash with wait states; the I-cache hides them. The D-cache stays
        // off until DMA buffers get a coherency plan.
        core.SCB.enable_icache();
        Mono::start(core.SYST, SYS_CLOCK_HZ);
        // The cycle counter times the IMU read and the tick (#322).
        core.DCB.enable_trace();
        core.DWT.enable_cycle_counter();

        let p = embassy_stm32::init(embassy_config());
        let mut param_flash = param_store::BoardFlash::new(p.FLASH, DRIVER_IRQ_PRIORITY);
        // embassy-time's timer enables its interrupt at P0 and takes no priority setting.
        // RTIC's `init` runs with interrupts off, so nothing fires before this.
        pac::Interrupt::TIM8_BRK_TIM12.set_priority(DRIVER_IRQ_PRIORITY);
        // The I2C and UART drivers enable their interrupts when built, in their tasks, at whatever
        // priority these set; DMA's come from `embassy_config`.
        for interrupt in [
            pac::Interrupt::I2C2_EV,
            pac::Interrupt::I2C2_ER,
            pac::Interrupt::I2C4_EV,
            pac::Interrupt::I2C4_ER,
            pac::Interrupt::USART1,
            pac::Interrupt::SDMMC2,
        ] {
            interrupt.set_priority(DRIVER_IRQ_PRIORITY);
        }

        // Active-low (LOW = lit): start all three HIGH (off). Red must stay on PE3: the crash
        // handlers drive it directly.
        let leds = [
            Output::new(p.PE3, Level::High, Speed::Low),
            Output::new(p.PE4, Level::High, Speed::Low),
            Output::new(p.PE5, Level::High, Speed::Low),
        ];

        #[cfg(feature = "link-native")]
        let (commander, telemetry, mut poller, usb_link, hil_source, log_writer, tune_storage) = {
            let LinkStorage {
                fc_link,
                queues,
                #[cfg(feature = "hil")]
                hil,
                #[cfg(not(feature = "hil"))]
                log,
                probes,
                autotune,
            } = cx.local.link_storage;
            pac::Interrupt::OTG_FS.set_priority(DRIVER_IRQ_PRIORITY);
            let (rx, tx, stream_in, stream_out) = queues.split();
            let config = FcLinkConfig {
                publisher: LinkPublisherConfig {
                    record_interval: Some(RECORD_INTERVAL),
                    ..LinkPublisherConfig::default()
                },
                ..FcLinkConfig::default()
            };
            let (poller, publisher, link_commander) = fc_link.wire_linked(rx, tx, config);
            #[cfg(feature = "hil")]
            let (poller, publisher, hil_source) = hil.wire(poller, publisher);
            #[cfg(feature = "hil")]
            let log_writer = None;
            // Every frame of an armed tick to the card, a record every tick.
            #[cfg(not(feature = "hil"))]
            let (publisher, hil_source, log_writer) = {
                let pins = sd_log::SdPins {
                    sdmmc: p.SDMMC2,
                    ck: p.PD6,
                    cmd: p.PD7,
                    d0: p.PB14,
                    d1: p.PB15,
                    d2: p.PG11,
                    d3: p.PB4,
                    power: p.PC13,
                };
                let (log, writer) = log.split(pins);
                (publisher.with_log(log, Duration::ZERO), (), Some(writer))
            };
            let failsafe = FailsafeCommander::new(
                link_commander,
                HoldCommander::default(),
                FailsafeConfig::default(),
            )
            .unwrap_or_else(|_| unreachable!("the default failsafe config is valid"));
            let guarded = EstimatorFailsafe::new(failsafe, EstimatorFailsafeConfig::default())
                .unwrap_or_else(|_| unreachable!("the default estimator failsafe config is valid"));
            let checked = CrashDisarm::new(guarded, CrashCheckConfig::default())
                .unwrap_or_else(|_| unreachable!("the default crash check config is valid"));
            let commander = AutotuneHold::new(checked, AutotuneHoldConfig::default())
                .unwrap_or_else(|_| unreachable!("the default autotune hold config is valid"));

            let pins = usb::UsbPins {
                otg: p.USB_OTG_FS,
                dp: p.PA12,
                dm: p.PA11,
            };
            let usb_link = UsbLink {
                pins,
                input: stream_in,
                output: stream_out,
            };
            usb_link::spawn().ok();
            (
                commander,
                publisher,
                poller,
                usb_link,
                hil_source,
                log_writer,
                (probes, autotune),
            )
        };
        #[cfg(not(feature = "link-native"))]
        let (commander, telemetry, mut poller, usb_link, hil_source, log_writer, tune_storage) = {
            let LinkStorage = cx.local.link_storage;
            (stub::HoldCommander, (), (), UsbLink, (), None, ())
        };

        let imu_pins = ImuPins {
            spi: p.SPI1,
            sck: p.PA5,
            mosi: p.PB5,
            miso: p.PG9,
            cs: p.PI9,
            drdy: p.PF2,
        };
        let Ok(imu) = Imu::new(imu_pins, IMU_SAMPLES_PER_TICK) else {
            panic!("the IMU didn't start");
        };
        let (imu_samples, imu_consumer) = cx.local.imu_queue.split();
        let (baro_samples, baro_consumer) = cx.local.baro_queue.split();
        let (mag_samples, mag_consumer) = cx.local.mag_queue.split();
        let (gnss_samples, gnss_consumer) = cx.local.gnss_queue.split();
        let baro = baro::Baro {
            pins: baro::BaroPins {
                i2c: p.I2C2,
                scl: p.PF1,
                sda: p.PF0,
                tx_dma: p.DMA1_CH0,
                rx_dma: p.DMA1_CH1,
            },
            buffer: cx.local.baro_bus,
            samples: baro_samples,
        };
        let mag = mag::Mag {
            pins: mag::MagPins {
                i2c: p.I2C4,
                scl: p.PF14,
                sda: p.PF15,
                tx_dma: p.BDMA_CH0,
                rx_dma: p.BDMA_CH1,
            },
            buffer: mag::take_bus_buffer()
                .unwrap_or_else(|| unreachable!("init runs once, and only it takes the buffer")),
            samples: mag_samples,
        };
        let gnss = gnss::Gnss {
            pins: gnss::GnssPins {
                usart: p.USART1,
                tx: p.PB6,
                rx: p.PB7,
                tx_dma: p.DMA1_CH2,
                rx_dma: p.DMA1_CH3,
            },
            ring: cx.local.gnss_ring,
            samples: gnss_samples,
        };

        let board_sensors =
            BoardSensors::new(imu_consumer, baro_consumer, mag_consumer, gnss_consumer);
        let source = source(board_sensors, hil_source);

        // Written to its static slot: `init` holds only the `Flight` it builds, not the copies
        // RTIC's by-value `Local` would add.
        let flight = cx.local.flight_slot.write(FlightLoop::new(
            commander,
            ComposedVehicle::new(
                Timed::new(Fused::new(source, PartTimed::new(estimator()))),
                NullActuator,
            ),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            CopterStabilizer::new(CopterStabilizerConfig::default()),
            TableMixer::quad_x(),
            Timed::new(telemetry),
        ));
        // Without the link there is no autotune: `()`, as `poller` is.
        #[cfg_attr(not(feature = "link-native"), allow(clippy::let_unit_value))]
        let autotune = wire_autotune(flight, tune_storage);
        // The airframe's values, before the saved params load over them: the defaults the link
        // reports, which a ground station's "reset to default" restores.
        snapshot_defaults(&mut poller, flight);
        let store = cx
            .local
            .store_slot
            .write(param_store::Store::new(cx.local.payload_slot));
        let (record, scratch) = (cx.local.record_slot, cx.local.scratch_slot);
        // Under `hil` the board flies a simulated airframe on the host's sensors: no gains a
        // real airframe saved, and no save.
        if !cfg!(feature = "hil") {
            store.load(flight, &mut param_flash, record, scratch);
        }
        flight.prime();

        heartbeat::spawn().ok();
        baro_task::spawn().ok();
        mag_task::spawn().ok();
        gnss_task::spawn().ok();
        imu_watchdog::spawn().ok();
        if log_writer.is_some() {
            log_writer::spawn().ok();
        }

        (
            Shared { store },
            Local {
                flight,
                poller,
                autotune,
                usb_link,
                leds,
                imu,
                imu_samples,
                tick_period: SamplePeriod::new(
                    TICK.as_secs_f32(),
                    TICK_PERIOD_TOLERANCE,
                    TICK_PERIOD_SMOOTHING_TICKS,
                ),
                baro,
                mag,
                gnss,
                param_flash,
                record,
                scratch,
                log_writer,
            },
        )
    }

    /// Reads the IMU on each data-ready edge; every [`IMU_SAMPLES_PER_TICK`]th sample, queues
    /// their mean for [`BoardSensors`] and spawns a tick. A tick still running then is an
    /// overrun: the new one is dropped, and its sample waits for the next. Pended by
    /// `imu_watchdog` with [`IMU_STALLED`] set, it restarts the IMU instead.
    ///
    /// Under `hil` the host's frames pace the loop: every read spawns `flight_step`, which steps
    /// only if a frame waits, so a frame waits at most one IMU period. A spawn while the last one
    /// runs isn't an overrun (the frame keeps in its queue), and the IMU's samples go unread.
    #[task(binds = EXTI2, priority = 3, local = [imu, imu_samples])]
    fn imu_ready(cx: imu_ready::Context) {
        if IMU_STALLED.swap(false, Ordering::Relaxed) {
            IMU_RESTARTS.fetch_add(1, Ordering::Relaxed);
            // A failed restart leaves the IMU stalled; the watchdog's next check tries again.
            let _ = cx.local.imu.restart();
            return;
        }
        let read_start = DWT::cycle_count();
        let sample = cx.local.imu.on_data_ready();
        #[cfg(feature = "hil")]
        let _ = flight_step::spawn();
        MAX_IMU_CYCLES.fetch_max(
            DWT::cycle_count().wrapping_sub(read_start),
            Ordering::Relaxed,
        );
        IMU_READS.fetch_add(1, Ordering::Relaxed);
        let Ok(sample) = sample else {
            IMU_ERRORS.fetch_add(1, Ordering::Relaxed);
            return;
        };
        let Some(sample) = sample else {
            return;
        };
        // A full queue means ticks aren't running; the next one takes the newest anyway.
        let _ = cx.local.imu_samples.enqueue(sample);
        #[cfg(not(feature = "hil"))]
        if flight_step::spawn().is_ok() {
            TICK_SAMPLE_CYCLES.store(read_start, Ordering::Relaxed);
        } else {
            OVERRUNS.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// One flight-loop tick on the IMU's newest sample. `dt` is the IMU's real tick period,
    /// measured between the reads that complete each tick's sample; `elapsed` is the time since
    /// the previous tick started, so telemetry streams keep their rates through an overrun.
    /// Before the step (`link-native`) the estimator failsafe gets the estimate's health
    /// ([`guard_estimate`]), then the link is read: its commands reach this tick, param writes
    /// apply between ticks, and diagnostics requests are answered with this tick's arm blockers.
    /// In that order a refused arm's drop can't swallow a request arriving this tick. Then the
    /// autotune runs ([`serve_autotune`]): told of any overrun since the last tick, it takes the
    /// link's start or stop and advances by `dt`.
    ///
    /// Under `hil` it steps only when the host's frame waits, on the frame's `dt`; the longest
    /// tick runs from this task's start (the poll and the step).
    ///
    /// Each stepped tick's stages go to `stage_stats` ([`stages`]), which the poll's stage timing
    /// reply reads.
    #[task(priority = 2, shared = [store], local = [
        flight,
        poller,
        autotune,
        tick_period,
        last_start: Option<u32> = None,
        last_sample: Option<u32> = None,
        last_overruns: u32 = 0,
        stage_stats: StageStats = StageStats::new(),
    ])]
    async fn flight_step(mut cx: flight_step::Context) {
        let start = DWT::cycle_count();
        guard_estimate(cx.local.flight);
        let stage_stats = &mut *cx.local.stage_stats;
        // Free: this task is the store's highest-priority user.
        cx.shared
            .store
            .lock(|store| poll_link(cx.local.poller, cx.local.flight, store, stage_stats));
        #[cfg(feature = "hil")]
        let Some(dt) = cx.local.flight.vehicle().source().sensors().pending_dt() else {
            return;
        };
        #[cfg(not(feature = "hil"))]
        let dt = {
            let sample = TICK_SAMPLE_CYCLES.load(Ordering::Relaxed);
            let period_s = match cx.local.last_sample.replace(sample) {
                Some(last) => {
                    let interval_s = sample.wrapping_sub(last) as f32 / SYS_CLOCK_HZ as f32;
                    cx.local.tick_period.update(interval_s)
                }
                None => cx.local.tick_period.period_s(),
            };
            // The estimate stays within 5% of 4 ms, so the cast can't saturate.
            Duration::from_nanos((period_s * 1e9) as u64)
        };
        let overruns = OVERRUNS.load(Ordering::Relaxed);
        let overran = core::mem::replace(cx.local.last_overruns, overruns) != overruns;
        serve_autotune(
            cx.local.poller,
            cx.local.autotune,
            cx.local.flight,
            dt.as_secs_f32(),
            overran,
        );
        let polled = DWT::cycle_count();
        let elapsed = match cx.local.last_start.replace(start) {
            Some(last) => cycles_to_duration(start.wrapping_sub(last)),
            None => TICK,
        };
        let step_start = DWT::cycle_count();
        cx.local.flight.step_timed(dt, elapsed);
        let step_cycles = DWT::cycle_count().wrapping_sub(step_start);
        #[cfg(all(feature = "link-native", not(feature = "hil")))]
        sd_log::set_armed(cx.local.flight.armed());
        TICKS.fetch_add(1, Ordering::Relaxed);
        #[cfg(not(feature = "hil"))]
        let tick_start = TICK_SAMPLE_CYCLES.load(Ordering::Relaxed);
        #[cfg(feature = "hil")]
        let tick_start = start;
        let tick_cycles = DWT::cycle_count().wrapping_sub(tick_start);
        MAX_TICK_CYCLES.fetch_max(tick_cycles, Ordering::Relaxed);

        let flight = &*cx.local.flight;
        let estimate = flight.vehicle().source().last_cycles();
        let telemetry = flight.telemetry().last_cycles();
        let parts = flight.vehicle().source().estimator().last_cycles();
        let control = step_cycles
            .saturating_sub(estimate)
            .saturating_sub(telemetry);
        let stage_cycles = [
            start.wrapping_sub(tick_start),
            polled.wrapping_sub(start),
            estimate,
            control,
            telemetry,
        ];
        cx.local
            .stage_stats
            .record(tick_cycles, stage_cycles, parts);
        #[cfg(feature = "bench-overrun")]
        bench_overrun();
    }

    /// Toggles green every second, and lights blue if the flight loop ran [`ON_RATE_TICKS`]
    /// times without an overrun, an IMU error, or an IMU restart in the last second, red if
    /// not. Under `hil` the host sets the rate, so blue needs only a step in the last second
    /// (red with no host sending). Stores each task's rate over the second, and at
    /// [`crash::SETTLE_S`] lets a crash restart the board.
    #[task(priority = 1, local = [leds])]
    async fn heartbeat(cx: heartbeat::Context) {
        let leds = cx.local.leds;
        let mut last_ticks = TICKS.load(Ordering::Relaxed);
        let mut last_reads = IMU_READS.load(Ordering::Relaxed);
        let mut last_faults = faults();
        let mut green_on = false;
        let mut seconds: u32 = 0;
        let mut next = Mono::now();

        loop {
            next += rtic_monotonics::fugit::ExtU32::millis(HEARTBEAT_PERIOD_MS);
            Mono::delay_until(next).await;
            let start = DWT::cycle_count();
            // A wake a period or more past its deadline is a slip, as `TaskHealth::slips` counts.
            let late_ms = sensors::now_ms().wrapping_sub(next.duration_since_epoch().as_millis());
            if late_ms >= HEARTBEAT_PERIOD_MS {
                HEARTBEAT_STATS.slipped();
            }
            seconds = seconds.saturating_add(1);
            if seconds == crash::SETTLE_S {
                crash::settle();
            }
            #[cfg(feature = "bench-crash")]
            if seconds == BENCH_CRASH_S {
                crash::bench_crash();
            }

            let ticks = TICKS.load(Ordering::Relaxed);
            let reads = IMU_READS.load(Ordering::Relaxed);
            let tick_rate = ticks.wrapping_sub(last_ticks);
            TICKS_LAST_SECOND.store(tick_rate, Ordering::Relaxed);
            IMU_READS_LAST_SECOND.store(reads.wrapping_sub(last_reads), Ordering::Relaxed);
            baro::STATS.mark_second();
            mag::STATS.mark_second();
            gnss::STATS.mark_second();
            #[cfg(feature = "link-native")]
            usb::STATS.mark_second();
            HEARTBEAT_STATS.mark_second();
            // Read once: a fault landing between a compare and a store would never show.
            let faults = faults();
            let on_rate = stepping(tick_rate) && faults == last_faults;
            last_ticks = ticks;
            last_reads = reads;
            last_faults = faults;

            green_on = !green_on;
            // Level::Low lights an LED.
            leds[LED_GREEN].set_level(Level::from(!green_on));
            leds[LED_BLUE].set_level(Level::from(!on_rate));
            leds[LED_RED].set_level(Level::from(on_rate));
            HEARTBEAT_STATS.run(start, true);
        }
    }

    /// Every [`IMU_STALL_MS`], restarts the IMU if it made no read since the last check: an
    /// INT1 left latched, or a chip that reset and lost its setup, sends no more data ready,
    /// and with it no ticks. It pends `imu_ready`, which owns the IMU, with [`IMU_STALLED`] set,
    /// then waits [`IMU_RESTART_GRACE_CHECKS`] checks for the chip to start sampling.
    #[task(priority = 1)]
    async fn imu_watchdog(_: imu_watchdog::Context) {
        let mut last_reads = IMU_READS.load(Ordering::Relaxed);
        let mut grace_checks = 0;
        loop {
            // From now, not from the last deadline: a late wake mustn't run two checks
            // microseconds apart, which no IMU read could land between.
            Mono::delay(rtic_monotonics::fugit::ExtU32::millis(IMU_STALL_MS)).await;
            let reads = IMU_READS.load(Ordering::Relaxed);
            let stalled = reads == last_reads;
            last_reads = reads;
            if grace_checks > 0 {
                grace_checks -= 1;
                continue;
            }
            if stalled {
                IMU_STALLED.store(true, Ordering::Relaxed);
                cortex_m::peripheral::NVIC::pend(pac::Interrupt::EXTI2);
                grace_checks = IMU_RESTART_GRACE_CHECKS;
            }
        }
    }

    /// Reads the barometer for as long as the board runs.
    #[task(priority = 1, local = [baro])]
    async fn baro_task(cx: baro_task::Context) {
        cx.local.baro.run().await
    }

    /// Reads the magnetometer for as long as the board runs.
    #[task(priority = 1, local = [mag])]
    async fn mag_task(cx: mag_task::Context) {
        cx.local.mag.run().await
    }

    /// Reads the GNSS receiver for as long as the board runs.
    #[task(priority = 1, local = [gnss])]
    async fn gnss_task(cx: gnss_task::Context) {
        cx.local.gnss.run().await
    }

    /// The link's frames over USB, for as long as the board runs (`link-native`).
    #[task(priority = 1, local = [usb_link])]
    async fn usb_link(cx: usb_link::Context) {
        cx.local.usb_link.serve().await
    }

    /// Writes the flight log to the microSD card for as long as the board runs ([`sd_log`]).
    /// Priority 0, below every other task: its card I/O blocks (the FAT library is
    /// synchronous), so it runs only in time nothing else wants, and never delays a tick.
    #[task(priority = 0, local = [log_writer])]
    async fn log_writer(cx: log_writer::Context) {
        if let Some(writer) = cx.local.log_writer.take() {
            writer.run().await
        }
    }

    /// Saves the params or erases the kept ones, as the link asked ([`param_store::run`]).
    #[task(priority = 1, shared = [store], local = [param_flash, record, scratch])]
    async fn param_save(mut cx: param_save::Context, job: lapwing_drivers::param_store::Job) {
        param_store::run(
            job,
            cx.local.param_flash,
            &mut cx.shared.store,
            cx.local.record,
            cx.local.scratch,
        )
        .await
    }

    /// Waits [`reboot::RESTART_DELAY_MS`] after a reboot request was accepted, so the reply
    /// saying so reaches the companion first, then hands the restart to the flight task.
    #[task(priority = 1)]
    async fn restart_board(_: restart_board::Context) {
        Mono::delay(rtic_monotonics::fugit::ExtU32::millis(
            reboot::RESTART_DELAY_MS,
        ))
        .await;
        reboot::mark_due();
    }
}

/// Whether a second's `ticks` count as the loop running: [`ON_RATE_TICKS`], or under `hil`
/// any, since the host's frames set the rate.
fn stepping(ticks: u32) -> bool {
    if cfg!(feature = "hil") {
        ticks > 0
    } else {
        ON_RATE_TICKS.contains(&ticks)
    }
}

/// The estimator's readings: the board's sensors, or under `hil` the host's frames, the board's
/// sensors then left unread.
#[cfg(not(feature = "hil"))]
fn source(board: BoardSensors, _hil: HilSource) -> Source {
    // The saved params load over the default before the first tick reads it.
    Mounted::new(board, ark_fpv::mount_config())
        .unwrap_or_else(|_| unreachable!("the board's default mount config is valid"))
}
#[cfg(feature = "hil")]
fn source(_board: BoardSensors, hil: HilSource) -> Source {
    hil
}

/// The estimator the board flies. Under `hil` it's told the simulated barometer's noise, as the
/// SITL examples tell theirs, so a HIL run and a SITL run fly the same estimator: the real
/// barometer's default reads the simulated one's noise as 40 times its size (#92).
#[cfg(not(feature = "hil"))]
fn estimator() -> FusionNav {
    FusionNav::default()
}
#[cfg(feature = "hil")]
fn estimator() -> FusionNav {
    FusionNav::new(FusionNavConfig {
        baro_noise_m: DEFAULT_BARO_NOISE_M,
        ..FusionNavConfig::default()
    })
}

/// Overruns, IMU errors, and IMU restarts since boot: any new one turns the heartbeat red.
fn faults() -> u32 {
    OVERRUNS
        .load(Ordering::Relaxed)
        .wrapping_add(IMU_ERRORS.load(Ordering::Relaxed))
        .wrapping_add(IMU_RESTARTS.load(Ordering::Relaxed))
}

fn cycles_to_duration(cycles: u32) -> Duration {
    Duration::from_micros(u64::from(cycles / CYCLES_PER_US))
}

/// Copies the flight loop's params as the defaults the link reports
/// ([`FcPoller::snapshot_defaults`]).
#[cfg(feature = "link-native")]
fn snapshot_defaults(poller: &mut Poller, flight: &Flight) {
    poller.snapshot_defaults(flight);
}

#[cfg(not(feature = "link-native"))]
fn snapshot_defaults(_poller: &mut Poller, _flight: &Flight) {}

/// Routes the link's waiting frames (commands to the commander's queue), serves params from
/// `flight`, answers diagnostics requests (the param store's from `store`, the stage timing from
/// `stage_stats`, which a reset zeroes), takes a bootloader touch on the USB port, and restarts
/// the board once an accepted reboot is due. A receive error can't happen: the router's buffer
/// holds any frame.
#[cfg(feature = "link-native")]
fn poll_link(
    poller: &mut Poller,
    flight: &mut Flight,
    store: &mut param_store::Store,
    stage_stats: &mut StageStats,
) {
    let _ = poller.poll(flight);
    if usb::BOOTLOADER_TOUCH.swap(false, Ordering::Relaxed) {
        // Nobody to tell: a refusal while armed drops the touch.
        let _ = diagnostics::reboot(true, flight);
    }
    reboot::restart_if_due(flight.armed());
    while let Some(request) = poller.diagnostics_request() {
        let reply = diagnostics::answer(request, flight, poller, store, stage_stats);
        let _ = poller.reply_diagnostics(reply);
    }
}

#[cfg(not(feature = "link-native"))]
fn poll_link(
    _poller: &mut Poller,
    _flight: &mut Flight,
    _store: &mut param_store::Store,
    _stage_stats: &mut StageStats,
) {
}

/// Hands the estimator failsafe what the estimate can be trusted for, the crash check the setpoint
/// the last tick flew, and the link failsafe guidance's ground reading from it (this board flies
/// copters, which alone may hand it over), as of the coming tick, dropping the link commander's
/// latched arm request while either holds the vehicle disarmed
/// ([`CrashDisarm::update`](lapwing::commanders::CrashDisarm::update)). Runs before the link is
/// polled, as that method requires.
#[cfg(feature = "link-native")]
fn guard_estimate(flight: &mut Flight) {
    let health = flight.vehicle().source().estimator().health();
    let setpoint = flight.limited_setpoint();
    let landed = flight.guidance().landed();
    let touched_down = flight.guidance().touched_down();
    let wing_may_carry = flight.guidance().wing_may_carry();
    flight.commander_mut().inner_mut().update(
        setpoint,
        landed,
        touched_down,
        wing_may_carry,
        health,
    );
}

#[cfg(not(feature = "link-native"))]
fn guard_estimate(_flight: &mut Flight) {}

/// Lends the flight loop the autotune probes' buffer and builds the supervisor in its slot: the
/// copter design search within the default envelope, its fits and designs spread over ticks
/// ([`AUTOTUNE_FIT_ROWS_PER_TICK`], [`AUTOTUNE_WALKS_PER_UPDATE`]).
#[cfg(feature = "link-native")]
fn wire_autotune(
    flight: &mut Flight,
    (probes, slot): (
        &'static mut MaybeUninit<ProbeBuffer>,
        &'static mut MaybeUninit<Autotune>,
    ),
) -> Tuner {
    // A fresh flight loop holds no buffer and runs no probe, so nothing comes back.
    let _ = flight.lend_probe_buffer(init_probes(probes));
    let plan = StagePlan::copter_design_search().map(|stage| {
        stage.spread(
            core::num::NonZeroUsize::new(AUTOTUNE_FIT_ROWS_PER_TICK),
            core::num::NonZeroUsize::new(AUTOTUNE_WALKS_PER_UPDATE),
        )
    });
    let autotune = Autotune::new(&plan, Envelope::default())
        .unwrap_or_else(|_| unreachable!("the copter design search is a valid plan"));
    slot.write(autotune)
}

/// Builds the probes' buffer in its slot. Kept out of `init` (`inline(never)`): the buffer's
/// value passes through this frame (33 KB, `just fw-size`), which would otherwise add to
/// `init`'s, the largest frame the stack check reads; at boot both are on the stack at once,
/// about 50 KB of 128 KB, with interrupts off.
#[cfg(feature = "link-native")]
#[inline(never)]
fn init_probes(slot: &'static mut MaybeUninit<ProbeBuffer>) -> &'static mut ProbeBuffer {
    slot.write(ProbeBuffer::new())
}

#[cfg(not(feature = "link-native"))]
fn wire_autotune(_flight: &mut Flight, _storage: ()) -> Tuner {}

/// Runs the autotune between ticks ([`lapwing_link::autotune::serve`]): tells it of an overrun
/// since the last tick (`overran`: a tick dropped, so the probe's timing can't be trusted),
/// serves the link's start or stop, and advances the run by `dt_s`. Its reports go down the
/// link, and to the flight log while armed; a probe's measurements stay on the board.
#[cfg(feature = "link-native")]
fn serve_autotune(
    poller: &mut Poller,
    autotune: &mut Tuner,
    flight: &mut Flight,
    dt_s: f32,
    overran: bool,
) {
    if overran {
        autotune.note_stall();
    }
    // The publisher drains the reports every tick, a few at most a step: none drop.
    let _ = autotune::serve(poller, autotune, flight, dt_s);
}

#[cfg(not(feature = "link-native"))]
fn serve_autotune(
    _poller: &mut Poller,
    _autotune: &mut Tuner,
    _flight: &mut Flight,
    _dt_s: f32,
    _overran: bool,
) {
}

/// How long `bench-overrun` holds a tick, in DWT cycles: 6 ms, past the next IMU mean (4 ms), so
/// that one is dropped as an overrun.
#[cfg(feature = "bench-overrun")]
const BENCH_OVERRUN_CYCLES: u32 = 6 * 1_000 * CYCLES_PER_US;

/// Holds one tick a second for [`BENCH_OVERRUN_CYCLES`], so the next is dropped as an overrun:
/// for the bench check that overruns reach the autotune (`bench-overrun`).
#[cfg(feature = "bench-overrun")]
fn bench_overrun() {
    if !TICKS.load(Ordering::Relaxed).is_multiple_of(LOOP_RATE_HZ) {
        return;
    }
    let start = DWT::cycle_count();
    while DWT::cycle_count().wrapping_sub(start) < BENCH_OVERRUN_CYCLES {}
}

/// Clocks and driver interrupt priorities for `embassy_stm32::init`.
///
/// - SYSCLK: HSI 64 MHz / 4 = 16 MHz × 50 = 800 MHz VCO, P / 2 = 400 MHz ([`SYS_CLOCK_HZ`]),
///   on VOS1; AHB and APB1-4 at / 2 = 200 MHz and 100 MHz, the H743's limits.
/// - PLL1_Q: VCO / 8 = 100 MHz, SPI1's kernel clock (embassy's default SPI1-3 mux) for the IMU
///   (#130).
/// - HSI48 trimmed from USB start-of-frame (CRS), the USB kernel clock (#155).
/// - PLL1_Q also clocks SDMMC2's kernel (100 MHz), which divides it to the card's 25 MHz bus
///   (`sd_log`): the mux's reset value (RM0433, `RCC_D1CCIPR.SDMMCSEL`), named so the card's
///   clock can't move with a default.
fn embassy_config() -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, HSIPrescaler, Hsi48Config, Pll, PllDiv, PllMul, PllPreDiv,
        PllSource, Sysclk, VoltageScale, mux,
    };

    let mut config = embassy_stm32::Config::default();
    let rcc = &mut config.rcc;
    rcc.hsi = Some(HSIPrescaler::DIV1);
    // CSI clocks the I/O compensation cell, which embassy enables only with CSI on.
    rcc.csi = true;
    rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    rcc.pll1 = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL50,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV8),
        divr: None,
        fracn: None,
    });
    rcc.sys = Sysclk::PLL1_P;
    rcc.ahb_pre = AHBPrescaler::DIV2;
    rcc.apb1_pre = APBPrescaler::DIV2;
    rcc.apb2_pre = APBPrescaler::DIV2;
    rcc.apb3_pre = APBPrescaler::DIV2;
    rcc.apb4_pre = APBPrescaler::DIV2;
    rcc.voltage_scale = VoltageScale::Scale1;
    rcc.mux.spi123sel = mux::Saisel::PLL1_Q;
    rcc.mux.usbsel = mux::Usbsel::HSI48;
    rcc.mux.sdmmcsel = mux::Sdmmcsel::PLL1_Q;

    config.bdma_interrupt_priority = DRIVER_IRQ_PRIORITY;
    config.dma_interrupt_priority = DRIVER_IRQ_PRIORITY;
    config.mdma_interrupt_priority = DRIVER_IRQ_PRIORITY;
    config
}

/// Records where it panicked ([`crash`]), then restarts the board, or before it has run
/// [`crash::SETTLE_S`] stops it with red lit alone.
///
/// Inlined into `core::panicking::panic_fmt`, which then reads only the location and drops the
/// panic's message: called instead, the handler keeps every panic message's formatting code,
/// 19.4 KB of flash (`just fw-size`). rustc warns that `inline` is ignored on an exported
/// function, yet it passes it on to LLVM, which inlines; if a release stops doing so, CI's flash
/// budget catches the growth.
#[panic_handler]
#[allow(unused_attributes)]
#[inline(always)]
fn panic(info: &PanicInfo) -> ! {
    crash::on_panic(info.location())
}
