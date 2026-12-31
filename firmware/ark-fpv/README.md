# ark-fpv

Lapwing firmware for the [ARK FPV](https://arkelectron.com/product/ark-fpv/) flight
controller (STM32H743, Cortex-M7), on [RTIC 2](https://rtic.rs/2/book/en/). Pins, buses, clocks,
memory map, flashing, and bench quirks: the [ARK FPV spec sheet](../../docs/hardware/ark-fpv.md).

RTIC owns scheduling and `embassy-stm32` the hardware, without the Embassy executor
([board runtime](../../docs/architecture/flight-loop.md#board-runtime)). Embassy's interrupts (DMA,
`embassy-time` on TIM12) run one NVIC level above the flight task.

**Status: stub.** It runs the core `FlightLoop` (`CopterGuidance` → `CopterStabilizer` →
`TableMixer::quad_x`) at 250 Hz (I-cache on), paced by the IMU (`src/imu.rs`): the IIM-42653 on
SPI1 samples at 1 kHz, its data-ready interrupt reads each sample, and every fourth spawns a
tick on the four's mean. The barometer (BMP388 on I2C2, `src/baro.rs`) and magnetometer
(IIS2MDC on I2C4, `src/mag.rs`) read at 50 Hz over DMA, each transfer failing after 10 ms; a
timeout or three failed reads in a row clear the bus and restart the chip
(`src/i2c_recovery.rs`). The GNSS receiver (an ARK SAM GPS on the GPS port, USART1 at 9600 baud,
`src/gnss.rs`) is set up at each boot for NAV-PVT at 5 Hz and read over DMA; no solution for 2 s
sets it up again. Each solution reaches the estimator with its age (the receiver's lag plus its
wait for the tick); the motors are placeholders
(`src/stub.rs`); the companion link runs over USB (`link-native`, the default):

| Component | Now | Replaced by ([`maiden-hover` milestone](https://github.com/wboayue/lapwing/milestone/11)) |
|---|---|---|
| Commander | `AutotuneHold` around a `CrashDisarm` around an `EstimatorFailsafe` around a `FailsafeCommander`: the link's commands (`LinkCommander`) while fresh, core's `HoldCommander` otherwise, armed only on an estimate that supports it and within 30° of level (the [arming lean](../../docs/architecture/flight-loop.md#arming-lean)), landing on a lost position and descending on a lost height, and disarmed after 2 s upside down on the ground (the [crash check](../../docs/architecture/flight-loop.md#crash-check)) or while tipping over at liftoff (the [liftoff guard](../../docs/architecture/flight-loop.md#liftoff-guard)); an [autotune](#autotune) flies from the hold, which the `EstimatorFailsafe` judges and a lost link ends. Without `link-native`, the stub `HoldCommander`: zero throttle, level, disarmed (armed with `bench-armed`) | receiver input as the fallback ([#134](https://github.com/wboayue/lapwing/issues/134)) |
| State source | `Fused<BoardSensors, FusionNav>`: the board estimator (core's `fusion-nav`) on the IMU (SPI1), barometer (I2C2), magnetometer (I2C4), and GNSS (USART1) | all of them checked together ([#133](https://github.com/wboayue/lapwing/issues/133)) |
| Actuator | `NullActuator`: discards motor commands | ESC output (PWM/DShot) |
| Telemetry | `LinkPublisher` over USB: heartbeat 5 Hz, state and output 50 Hz, record 10 Hz; armed, every frame also to the [microSD card's flight log](#flight-log-on-the-microsd-card), a record every tick. Without `link-native`, `()` | |

No motors are driven. The estimator is the one the board will fly on, so its flash and timing
are real: it adds 64.3 KB of flash (46.6 KB to 110.9 KB) and 6 KB of RAM, and fusion-nav
measures its worst IMU step on this board at 280 µs, against the 4 ms tick. The IMU adds 5.7 KB
(202.3 KB to 208.1 KB with the link), the barometer and magnetometer 20.7 KB more (208.0 KB to
228.7 KB).

## Build

This is a nested workspace, excluded from the repo root. Build it from this directory so
`.cargo/config.toml` (target `thumbv7em-none-eabihf`, linker script) applies. Running with
`--manifest-path` from the root would target the host instead. From the repo root, the `just`
recipes handle this:

```bash
just fw-build   # release build
just fw-size    # flash/RAM usage and the largest stack frames (cargo install cargo-binutils; rustup component add llvm-tools)
```

A `features` argument replaces the default features. `just fw-build bench-armed` (or `cargo
build --release --no-default-features --features bench-armed` here) builds without the link and
arms the stub `HoldCommander`, so each tick runs guidance, the stabilizer, and the mixer instead
of the disarmed short path; use it to check loop timing on the board (blue LED). Flash is the
same as the stub's disarmed build. Never ship it with real ESC output. With the link, arm through
the pilot (`just fc-diag arm`) or from the ground station instead (no motors are driven); `bench-armed` and `link-native` together
fail to build.

| Feature | Default | What it does |
|---|---|---|
| `link-native` | on | The companion link over USB (below): a link-fed `FailsafeCommander`, telemetry, and params |
| `bench-armed` | off | Arms the stub commander, without the link, for timing checks |
| `bench-bus-stall` | off | Stalls the baro and mag buses once, 10 s after they start, for the bus recovery check (bench check 6) |
| `bench-crash` | off | Crashes once a boot, 15 s after it: a panic, then a fault (an unmapped read), then a stack overflow, then none, for the crash record check (bench check 9) |
| `bench-overrun` | off | Holds one tick a second for 6 ms, so the next is dropped as an overrun, for the autotune's stall check (bench check 15). Turns on `link-native`; not with `hil` |
| `bench-param-fault` | off | Cuts each param save with a reset, one point a save: mid-erase, after the erase, mid-payload, before the header, the header programmed into an uncorrectable word, then none, and round again, for the param store check (bench check 10). Turns on `link-native` |
| `hil` | off | Hardware in the loop (below): flies on a host's sensor frames, never its own sensors. Keeps no params. Turns on `link-native`. Never fly it |

The link adds 67.6 KB of flash (212.9 KB to 280.5 KB, text + data) and 20.9 KB of RAM (static
data, the frame queues and the USB task's buffers): `just fw-size`. Every build keeps each panic's
location for the crash record, about 33 KB of the flash; the param store adds 10,604 B
(279,880 B to 290,484 B in CI's build; a local build differs by a few hundred bytes with its
checkout's path, which the panic locations hold) and 13,360 B of RAM (its buffers and the
defaults' snapshot).
The params' defaults the link reports (`FcPoller::snapshot_defaults`, the link's own copy of
the airframe's values) add 968 B of flash and 1,156 B of RAM (293,032 B to 294,000 B, text +
data, both built in one checkout). The microSD card's flight log adds 32,584 B of flash (294,056 B
to 326,640 B, local builds: the FAT32 library, the SDMMC driver, and the log's own writes) and
170,324 B of RAM (its 128 KB ring, a 4 KB chunk, a 16 KB stage, and the card's 16 KB of
transfer buffers). `-C target-cpu=cortex-m7` (`.cargo/config.toml`), which runs `f64` on the
M7's double-precision FPU instead of in software, adds 12,868 B (342,892 B to 355,760 B), and the
autotune 27,032 B more (to 382,792 B) and 40,644 B of RAM (the probes' 37 KB buffer and the
supervisor), local builds.

The release profile is size-tuned (`opt-level = "s"`, LTO). CI builds the firmware and prints
its size, so a core change that breaks the link fails the PR and flash growth shows in the log.

## Companion link over USB

With `link-native`, the board's USB port is a CDC-ACM serial device (`1209:0001`, "ARK FPV")
carrying the link ([`lapwing-link`](../../crates/lapwing-link/README.md)): `/dev/ttyACM*`
on Linux, `/dev/cu.usbmodem*` on macOS. Plug it in and run the pilot on it, then open QGC:

```bash
just pilot --link serial:/dev/ttyACM0:921600            # Linux
just pilot --link serial:/dev/cu.usbmodem14101:921600   # macOS: ls /dev/cu.usbmodem*
```

The baud rate is ignored. The board boots into its failsafe hold (disarmed) and takes the
companion's commands once its frames have flowed for a second; when they stop for a second it holds
again (`FailsafeConfig::default`), and the heartbeat's `link_ok` reads `false`; armed, it lands after
10 s of the hold (`FS_LAND_AFTER`) and disarms on touchdown, or, at rest on the ground, disarms after
4 s of it (`FS_GND_DISARM`). The pilot passes
the bridge's heartbeats, which it sends only while a ground station is connected ([bridge
README](../../crates/lapwing-bridge/README.md)): the board holds until a ground station (QGC)
connects, however long the pilot has run, and takes commands a second after
([#836](https://github.com/wboayue/lapwing/issues/836)), or until an agent arms it through the
pilot (`just fc-diag arm`), whose hold heartbeats it ([pilot
README](../../crates/lapwing-pilot/README.md#arming-for-an-agent)). Unplugging and replugging the cable
(on battery power) or restarting the pilot reconnects without a reboot. The board writes only while
a host program has the port open (DTR set: the pilot sets it when it opens the port and clears it
when it closes), dropping frames as they queue otherwise, so a reconnected pilot starts from
current telemetry; a frame the host stopped reading in the middle of reaches the next reader broken
and fails its CRC. A frame the host was cut off sending in the middle of is dropped at the next
connection. A USB task below the flight task does the I/O through two frame queues, so the flight
loop never waits on the bus; a full transmit queue drops the newest frame, counted in the
publisher's `send_errors`. Params are served between ticks. `just fc-diag health` reports the flight
loop's and the IMU's rates, their longest runs (the loop's from the IMU read that completed its
sample to the step's end, in µs), overruns, each sensor task's and bus's counters, the USB task's
polls and longest poll, and the heartbeat's runs and late wakes (slips). `just fc-diag stages`
splits the loop's tick into its stages: `Wait` (from the IMU read to the tick's start: the read,
the spawn, and any higher-priority work), `Link` (the estimator's health to the failsafe, the
link's poll: routing, params, diagnostics answers, then the tick's `dt` and the autotune's step,
an angle design's slice included), `Estimate` (the sensors' reads and the
estimator's update), `Control` (commander, guidance, stabilizer, mixer, actuate, and a probe's fit of its window), and `Telemetry` (the
publisher, the flight log's copy included), each with its mean and longest run since boot or the
last reset and its time in the longest tick (`src/stages.rs`). Until the first reset the longest
tick is the one the health report's FlightLoop longest run times (the health report isn't reset);
its stages add up to it less the `untimed` row: the time since the last tick, taken before the
step, and the log's armed flag and the tick count after it. A stage's
longest run and the longest tick may come from different ticks. The IMU's task, above the flight
task, preempts it about three times a tick: each read's time lands in whichever of `Link`,
`Estimate`, `Control`, or `Telemetry` it interrupts. Under `hil`, `Wait` is 0 and the
ticks run from the task's start, as the health report's do. A second table splits `Estimate` by
the estimator's parts (`FusionNav::estimate_with`, timed by `PartTimed`): `Start` (aligning, or
a restart), `Predict` (with the unaided position hold, which runs inside it), `Baro`, `Mag`,
`GnssPosition`, `GnssVelocity`, and `Output`, each with the ticks it ran on, its mean over those,
its longest run, and its time in the longest tick; `Sensors` is `Estimate`'s time in that tick
less the parts: the sensor reads, `Fused`'s sensor stats, and the timing's own bookkeeping. As
with the stages, an IMU read lands in whichever part it interrupts, so a part's longest run can
include one. A part with no runs is left out of the table (`--json` keeps it). `just fc-diag stages --reset` reads the
timing and zeroes it, armed or not, so the next `stages` covers a window: arm, reset, fly, read. `just fc-diag crash` says
why the board last reset (`RCC_RSR`) and where it panicked or faulted before, kept across the
reset in RTC backup registers and cleared by the boot that reads it, so it reads the same all
that boot. A panic or fault restarts the board once it has run 10 s; earlier, it stops with red
lit alone, so a crash at every boot doesn't loop. `just fc-diag reboot` restarts the
board and `just fc-diag dfu` restarts it into the ROM DFU bootloader, both refused while armed. The
pilot on a Raspberry Pi: the [pilot
README](../../crates/lapwing-pilot/README.md#on-a-raspberry-pi).

## Params across a power cycle

The board keeps the params changed from its defaults in bank 2's sectors 5 and 6
(`lapwing_drivers::param_store`, its flash in `src/param_store.rs`; the design:
[config](../../docs/architecture/config.md#persistence)). At
boot, before the first tick, it copies the defaults for the link to report (QGC's "Reset To
Default"), then loads the newest valid record over them. A save writes
the other sector, header last, so a power cut mid-save boots the record before. Through the
pilot, QGC's param edits are saved on their own once they go quiet for a second, disarmed, and
QGC shows "Params saved" ([bridge](../../crates/lapwing-bridge/README.md#param-autosave)); by
hand:

```bash
just fc-diag params          # what the boot loaded, and the last save or erase
just fc-diag params-save     # save now; exits 0 once saved, 1 refused (armed) or failed
just fc-diag params-erase    # forget them: the next boot flies the defaults
```

A save or erase is refused while armed, takes about 2 s (an erase of one 128 KB sector), and
doesn't slow the loop: the H743 erases bank 2 while it runs from bank 1
([finding](../../docs/findings/ark-fpv-flash-store.md)). `just fw-flash` keeps the params;
a DFU mass erase clears them. Each sector takes 10,000 erases, about 20,000 saves. The `hil`
build loads none and answers a save `Unsupported`.

## Flight log on the microSD card

With `link-native` (not `hil`), the board writes one log file per arming to a microSD card:
every frame its publisher sends from arm to disarm, with a record every tick (250 Hz) where the
link gets one every 100 ms. The file is a [flight log](../../crates/lapwing-link/README.md), the
format `just pilot --log` writes, so the same tools read it.

1. **Card:** FAT32, any size the FAT32 format takes (up to 2 TB; an SDXC card comes formatted
   exFAT, so reformat it FAT32). A card PX4 formatted works as it is. The firmware makes
   `/LOGS` if it's missing.
2. **Insert** it with the board off or on: no card detect, so a disarmed board looks for a card
   every 2 s. `just fc-diag log` reads `ready` once it is mounted (exit 0), `no card` without
   one (exit 1).
3. **Arm:** the log opens at `/LOGS/L0000001.LOG` on an empty card, else the highest number
   there plus one, and fills at about 66 KB/s (92 KB/s at most; 240 to 330 MB an hour), synced
   every second. `fc-diag log` reads `logging`, the file, and its bytes. The file takes a run of
   512 MiB of free space in one piece when it opens (97 minutes at 92 KB/s), found by the
   disarmed probe beforehand, so opening takes about 0.1 s however full the card is; a card
   with no free run that long gives it the longest it has, and one with none of 16 MiB reads
   `full`. A log that fills its run stops there (`full`) until the next arming. The probe
   scans the card's FAT for that run once after each disarm (0.5 s on a 32 GB card, about
   1.5 s with 100 GB used); an arming during that scan waits for it, and on a card that full
   can drop frames.
   **Disarm:** the writer drains what is queued, pads the file to a 512-byte block with zeros
   (read as empty frames), and closes it, giving back the part of the run it didn't use.
   **Power cut:** the file reads whole up to its last sync, at most a second before the cut,
   and the next boot logs on. Until the file is deleted, it still holds the rest of its run
   (up to 512 MiB, invisible: the file's size stops at the sync); a computer's disk check
   (`fsck_msdos`, `chkdsk`) gives it back; the board trimming it at the next boot is planned
   ([#921](https://github.com/wboayue/lapwing/issues/921)). No reserved space is ever read as log: the only
   zeros in a file are the close's padding, which `log_to_csv` reads as empty frames.
4. **Copy** `/LOGS` off the card (the files carry no date: 1980-01-01) and decode one:

   ```bash
   cargo run --release --bin log_to_csv -- /Volumes/<card>/LOGS/L0000001.LOG flight.csv --json
   ```

   Its summary counts the records (one per tick), `lost_records` (0 for a log with no gap), and
   frames that failed to decode.

`just fc-diag log` (`just fc-diag --json log` for the data) reports the state, the file, its bytes,
and since boot the frames dropped, the card writes that failed, the ring's high-water mark against
its 128 KB, the longest write, and the longest create (a log's start). It exits 0 when every log
since boot is whole (`ready` or `logging`, nothing dropped, no write failed), 1 otherwise: no card,
a full card (no room, or every file number taken), a card error (which closes the log until the next
disarmed look), or a frame dropped. The writer runs below every other task, so none of this touches
the loop: a card that stalls longer than the ring holds (about 1.4 s at 92 KB/s) drops frames,
counted, and the records show the gap ([finding](../../docs/findings/ark-fpv-sd-card.md)). Nothing
is looked for while armed: a card inserted then waits for the next disarm. The wiring, clocks, and
card formats: the [spec sheet](../../docs/hardware/ark-fpv.md#microsd-card).

## Board rotation

The board flies arrow forward, component side up. Mounted another way, set `SENS_BOARD_ROT` to
how it sits, as PX4 numbers it: the right angles of PX4's `Rotation` enum, which ArduPilot's
`AHRS_ORIENTATION` shares (0 none, 2 yaw 90: arrow to the right, 4 yaw 180, 6 yaw 270, 8 roll
180: upside down, arrow forward, 12 pitch 180: upside down, arrow back, and the rest of 0–22's
even codes and 24–37; QGC lists them by name). Every IMU and magnetometer reading turns from the
board's axes into the airframe's, after each sensor's own mounting and the magnetometer's
calibration, so a magnetometer fit holds however the board is mounted
([config](../../docs/architecture/config.md#board-rotation)). The rotation is read at the first
tick, so set it, save, and reboot:

```bash
curl -s -X POST 'http://127.0.0.1:14580/params?require=disarmed' -d '{"SENS_BOARD_ROT": 2}'
just fc-diag params-save
just fc-diag reboot
```

A value that names no right angle (1, 2.5, 38) is refused. `just fc-diag raw` reads the
accelerometer in the board's axes, before the rotation. The `hil` build has no such param: its
readings come from the simulated airframe.

## Hardware in the loop

`hil` flies the board's firmware against RealFlight, the board's own estimator included
([`lapwing-link`'s `hil`](../../crates/lapwing-link/README.md#hardware-in-the-loop),
[design](../../docs/architecture/simulators.md#hardware-in-the-loop)). Flash it, then run the
host, which owns the board's USB port and stands in for it on the link; the pilot (or
`link_pilot`) connects to the host as to a SITL example:

```bash
just fw-flash hil
just fly-hil --board /dev/cu.usbmodem2101 --record hil.csv   # then: just pilot + QGC, or just link-pilot
just fly-hil --board /dev/cu.usbmodem2101 --bench            # no RealFlight: a vehicle at rest, for the round trip
just fw-flash                                                # back to the default build after
```

Under `hil`, each IMU sample polls the link, and the loop steps once per host frame, on the
frame's `dt`: the host's frames clock it, at up to 250 Hz. The board's sensor drivers still run,
so its CPU and bus load stay as in flight, but their readings go unused; its `FusionNav` is told
the simulated barometer's noise. It sends a full record every tick, beside each tick's answer.
Between hosts it doesn't step, so it sends nothing (no heartbeat, no diagnostics replies) and
keeps its estimate: the host restarts the board at start and disarms it when it stops. The
board builds core's default guidance and stabilizer and keeps no params, so after the restart
the host sets the QuadCopterX's (`airframes::quadcopter_x`'s, where they differ from core's),
each echoed before the first frame. Every field the airframe changes has a param, and its mixer
is the board's `TableMixer::quad_x`, so the board flies the airframe the host simulates. It
keeps no flight log (`fc-diag log` reads `unsupported`). The build is 345.4 KB of flash (text +
data) and 82.3 KB of RAM: `cargo size --release --no-default-features --features hil` here.

An autotune under `hil` flies RealFlight's QuadCopterX from the board, starting from the
airframe's gains the host set: `just link-pilot --autotune` (UDP, to the host) arms it, climbs,
starts the run, prints each report, and lands once it ends. `just fly-hil --gyro-noise-radps
<rms>` sets the host's synthesized gyro noise (0.01 rad/s by default); the board's `FusionNav`
keeps its default gyro noise assumption. A larger one makes the autotune's fits read noisy, for
a run on the board's slower integrated fit. HIL paces ticks by the host's frames, so it counts
no overruns: a slow tick shows as a long round trip in the `--record` summary, not as a stall.


## Autotune

With `link-native` the board runs core's autotune supervisor between ticks: the copter design
search (`StagePlan::copter_design_search`, nine stages: roll and pitch rate and angle designed
from a fit of each axis, yaw rate searched, then the four searched from the designs), flown from
an `AutotuneHold` where the vehicle is, within `Envelope::default`
([design](../../docs/architecture/autotune.md#autotune)). The link starts and stops it
(`Uplink::Autotune`): QGC's `MAV_CMD_DO_AUTOTUNE_ENABLE` through the pilot, `just fc-diag autotune
start` or `stop` through the pilot, or `link_pilot --autotune` under HIL. A start is refused
disarmed; a stop, a disarm, the sticks taking over, a lost link (the link failsafe's hold then
flies, and lands if the link stays lost), or the estimator failsafe's land or descend (on a lost position or height under the
hold) put back the gains the run started from.
Each step goes down the link as an `AutotuneReport`, which the pilot shows in QGC's messages,
and, armed, into the [flight log](#flight-log-on-the-microsd-card); a probe's measurements stay
on the board. Tuned gains fly until reboot: `just fc-diag params-save` keeps them.

The board's tick can't hold a noisy window's fit or an angle design whole (whole, they take
1.83 s and 24.6 ms on the M7: [timings](../../docs/findings/ark-fpv-autotune-timing.md)), so both
are spread over ticks (`StagePlan::spread`): the fit runs 1,400 rows a tick, about 0.5 ms, in
the stabilizer's probe (`Control`), and the design one frequency-grid walk an update, about
1.4 ms, in the supervisor's step (`Link`). Each overrun the board counts (`OVERRUNS`, a tick
dropped) tells the supervisor its probe's timing can't be trusted (`Autotune::note_stall`):
the measurement runs again, and three stalled in a row fail the stage `Stalled`. A stall while
a probe only fits its recorded window doesn't count.

## Flash

With the board on USB running the firmware, no hands are needed:

```bash
just fw-flash   # needs dfu-util; exits 0 once the new firmware is back on USB
```

It asks the board into the ROM DFU bootloader (through a running pilot, or on the USB port
directly; failing both, with the 1200-baud touch: opening the port at 1200 baud and closing it,
which needs no link protocol, so a board on another `PROTOCOL_VERSION` than the host still enters
DFU; refused while armed, like the request), writes one 128 KB sector per dfu-util call, and waits
for the board to come back: the ROM's DFU leave never starts the firmware, so the watchdog the
firmware armed on its way into DFU resets the board about 35 s after the last sector began. The
measurements behind this: the [DFU finding](../../docs/findings/ark-fpv-dfu.md). Exit 1: the board
didn't enter DFU, or a write failed; exit 2: flashed but not back within 60 s.

On Linux, a port keeps its settings between opens: after a touch refused while armed, a
program that opens and closes the port without setting a baud rate touches it again, so reset
it with `stty -F <port> 921600`.

A board that can't answer (no firmware, a build without `link-native`, or one older than the touch)
goes into DFU by hand: hold **BOOT0** while plugging it in, then run `just fw-flash`. No watchdog
runs then, so it exits 2; replug to boot the new firmware. A DFU request nobody flashes after boots
the old firmware again within ~40 s.

## Verification

Run the board suite after a firmware or driver change and before any flight, the board on the
desk and nothing else on its port:

```bash
just board-check --serial /dev/cu.usbmodem2101   # guided: prompts on stderr for each pose
just board-check --serial /dev/cu.usbmodem2101 --auto --json   # unattended, the board flat and still
just board-check                                 # through a running just pilot (no link checks)
just board-check --serial /dev/cu.usbmodem2101 --pose right-edge-up --pose-timeout-s 60   # one guided step
```

`--pose` (`flat`, `right-edge-up`, `nose-up`, `turn`) runs one guided step and prints only its
rows, so an agent can drive the guided checks: it tells whoever holds the board what to do,
then runs that step. `--pose-timeout-s` (20 s) is how long each pose may take.

It checks the firmware is the commit checked out; the flight loop's rate, overruns, and last
reset; every sensor's health, rate, and bus; the link (no decode errors, a frame over a 64-byte
USB packet decoded, a reconnect with no reboot: `--serial` only); at rest, gravity's magnitude,
the gyro's bias, the barometer's height and noise, and the calibrated field's strength; GNSS
whenever a receiver answers, its satellites and accuracy once it has a 3D fix (`--gnss`,
outdoors: a receiver and a fix required); the estimate trusted with no arm blockers; and,
guided, level, the right edge and the nose raised, and a quarter turn. Each row names its band's
source (the datasheet, a spec sheet in [`docs/hardware/`](../../docs/hardware/README.md), or a
bench check below); exit 0 when none fails. It covers bench checks 2, 3, 5, and 4 at rest; the
checks below that it doesn't stay by hand, and RC, the outputs, and battery voltage wait on
their drivers (#134, #135, #137). Flight logic itself is verified on the host
([verification](../../docs/architecture/verification.md)).

Two at-rest rows read the room as well as the board. The calibrated field's strength fails
near steel, house wiring, or magnets (a laptop's speakers and lid, a tablet) with the board
fine: run it a meter or more from them, and move the board and rerun before suspecting it.
The barometer's height is against boot, so on a board up for a while indoor pressure drift
reads past its band: `just fc-diag reboot` and rerun.

Bench check, over USB through `just pilot --link serial:<port>:921600`:

1. The board boots to blue (LEDs below).
2. `just fc-diag health` exits 0: FlightLoop near 250 Hz with no overruns, Imu near 1000 Hz,
   Baro and Mag near 50 Hz, `Spi(1)`, `I2c(2)`, and `I2c(4)` with no errors (with a GPS
   attached, Gnss near 5 Hz and `Uart(1)` with no errors), and the firmware
   version is the commit under test (its first 10 hex digits, `-dirty` when built with
   uncommitted changes). Once the estimate has aligned, at rest, it reads `arm blockers: none`.
3. IMU: board flat and still, roll and pitch read within 2° of level (a `--log` flight log
   through `log_to_csv`); raising the USB (right) edge reads negative roll.
4. Barometer: `just fc-diag raw` reads the height above boot within 0.5 m at rest, and about
   1.3 m higher with the board raised 1.3 m, holding there
   ([BMP3xx spec sheet](../../docs/hardware/bmp3xx.md#observed)).
5. Magnetometer, level and away from the desk (steel and the laptop bend the field): the
   heading (`yaw`, from a `--log` flight log) follows the board through a full turn and reads
   north, east, south, and west within 15° of a phone compass.
6. Bus recovery, on a `just fw-flash link-native,bench-bus-stall` build: 15 s after boot,
   `just fc-diag health` shows Baro and Mag back near 50 Hz with 1 slip each (a restart), a
   longest run near 10 000 µs (the timed-out read), `I2c(2)` and `I2c(4)` with 1 error each,
   and Mag's reads within a few of Baro's (a restart that failed its first start lags by 50, its
   1 s retry).
   Reflash the default build after.
7. GNSS, outdoors with an ARK SAM GPS on the GPS port and open sky: within about a minute of
   power, `just fc-diag raw` reads a 3D fix with 8 or more satellites and a horizontal accuracy
   under 3 m, and `just fc-diag health` shows `gnss` at 5 Hz. Held still, the position wanders
   a few meters, well past the accuracy it reports ([measured](../../docs/hardware/ark-sam-gps.md#measured)).
8. Arming, through the pilot with no QGC (`just fc-diag arm`, `just fc-diag disarm`; QGC's arm
   works the same): turn the board through every axis, about half a turn a second, for 15 s,
   then set it down still. While `just fc-diag health` lists `EstimatorHeading` (about 10 s
   after it's set down), `just fc-diag arm` exits 1 naming it and the board stays disarmed;
   once the blockers clear, it exits 0 (`armed: held 120 s, then disarmed`), and `just fc-diag
   health` and `curl http://127.0.0.1:14580/status` read armed (`fc.armed`, `active_source`
   `arm`). `just fc-diag disarm` exits 0, and both read disarmed. A reboot doesn't open this
   window: the tilt blocker clears about 2 s after boot, before the pilot's link to the
   rebooted board is back (about 4 s).
9. Crash record: after `just fw-flash`, `just fc-diag crash` reads `reset: Watchdog, no panic or
   fault` (the watchdog brings the board out of DFU); after `just fc-diag reboot`, `reset:
   Software`. On a `just fw-flash link-native,bench-crash` build, read `just fc-diag crash` about
   20 s after each restart: a panic at `src/crash.rs` (the board restarts itself 15 s after
   boot), then a fault with a frame (CFSR `0x00008200`, a precise bus fault at BFAR
   `0x20020000`), then a fault with no frame (the stack overflow, SP below `0x20000000`), then
   neither. Reflash the default build after.
10. Params: `just fc-diag params-erase`, then `just fc-diag reboot`; `just fc-diag params` reads
    `boot: empty`. Change a param in QGC: it shows "Params saved". Reboot: `params` reads `boot:
    loaded`, 1 applied, and QGC shows the new value. Save and reboot 20 times (`params-save`,
    `reboot`): each boot loads the save before it, the sectors alternating, and `just fc-diag
    health` shows no overruns. Armed (`just fc-diag arm`, or from QGC), `params-save` is refused, and an edit made while
    armed is not saved, however long the board stays armed, until disarm. `just fw-flash` keeps
    the record. Power the board off and on: the record loads. On a `just fw-flash
    link-native,bench-param-fault` build, with two or more params changed (a payload of two
    words, so the mid-payload cut falls between them), `params-save` until one completes (the
    next cut sits in a backup register, which a reflash keeps), then six times, each
    followed by `params` once the board is back: the first five boots load the record before the
    save (mid-erase, after the erase, mid-payload, before the header, the header unreadable), with
    `just fc-diag crash` showing a software reset and no fault; the sixth saves. Reflash the
    default build after.
11. Flight log, with a FAT32 card: `just fc-diag log` reads `ready` within 3 s of boot. Arm
    (`just fc-diag arm --hold-s 900`, or from QGC), wait 10 minutes, disarm (`just fc-diag
    disarm`): `log` reads `ready`, the new file's bytes, 0 frames dropped,
    0 write errors, and `just fc-diag health` shows 0 overruns and a FlightLoop longest run
    within 100 µs of a build without the log on the same board (`main`'s, armed as long). Copy
    the file to the computer: `log_to_csv --json` counts about 250 records a second and
    `lost_records` 0. Arm again and pull the board's power a minute in: back on the card, the
    file decodes up to its last sync (a second before the cut), and the next arming numbers the
    file after it. With no card: `log` reads `no card` and exits 1, and an armed minute shows no
    overruns. With a card that has no room left: `log` reads `full` and exits 1, and the loop
    runs on.
12. Stage timing: armed for a minute (`just fc-diag arm`; GNSS attached, a card in, `just fc-diag health` polling),
    with no `stages --reset` since boot, `just fc-diag stages` exits 0, its longest tick equals
    the health report's FlightLoop longest run (both time the same tick, unless a longer one came
    between the two requests), and `untimed` is under 1% of the longest tick (the first bench
    read 5 µs of 2,289). The parts in the longest tick account for its `Estimate` time but
    `Sensors`, which stays under 30 µs: the bench read 10 µs of a 2,051 µs longest tick and 10
    µs of 2,111 µs (about 0.5%, #942), and the bound leaves three times that for the parts' and
    the stage's µs, each rounded down apart. `stages --reset` exits 0, and a `stages` right
    after it counts only the ticks since (a few hundred, not the minute's 15,000).
13. Board rotation, with the board fixed to a box marked with the airframe's forward:
    mounted yawed 90° (arrow to the box's right), `SENS_BOARD_ROT` 2, saved, rebooted (above):
    the box level reads roll and pitch within 2° of level; raising the box's right edge reads
    negative roll, and its nose positive pitch; the box's nose to north, east, south, and west
    reads within 15° of a phone compass each (as check 5). Repeat with the board upside down,
    arrow forward, and `SENS_BOARD_ROT` 8. Set it back to 0, save, and reboot after.
14. Magnetometer calibration, with the board fixed where it flies (a box, the vehicle):
    `fc_diag mag-cal --apply` (below) exits 0 with `saved`. Armed (`just fc-diag arm`, or from QGC), `mag-cal --apply`
    exits 1, `refused`, and `curl http://127.0.0.1:14580/params` shows the nine unchanged; a
    `MAG_HARD_X` edit in QGC while armed is refused, its old value kept;
    `fc_diag health` meanwhile shows no overruns. Power the board off and on: `fc_diag raw` reads
    the field, `fc_diag health` shows Mag near 50 Hz, and the heading reads within 15° of a phone
    compass at north, east, south, and west (check 5).
15. Autotune stalls, on a `just fw-flash bench-overrun` build: `just fc-diag health` counts
    about one overrun a second (red lit). Arm (`just fc-diag arm --hold-s 300`), then `just
    fc-diag autotune start` exits 0 (`started`); QGC's messages, or the pilot's log, show
    "AutoTune: 1/9 roll rate", then after three stalled measurements in a row "AutoTune: roll
    rate failed: host stalled" (`StageFailed { reason: Stalled }`), and `just fc-diag autotune stop`
    exits 0 (`stopped: start gains back`). Disarmed, `autotune start` exits 1 (`refused:
    NotArmed`). Reflash the default build after.
16. Link lost on the ground, the board still, a card in: arm through the pilot (`just fc-diag
    arm`), stop the pilot (Ctrl-C), wait 10 s, and start it again: `just fc-diag health` and `curl
    http://127.0.0.1:14580/status` read disarmed (`fc.armed` false). In the card's flight log
    (`log_to_csv`), `failsafe` reads 1 for the last 4 s, `landed` is `NaN` until then and 1 from
    there on, and the file ends there: a disarmed tick isn't logged. Then the same with the pilot
    down for 3 s: `fc.armed` reads true right after it's back, then false with no command sent,
    5 s after the pilot stopped (no waypoint or moved stick takes the vehicle back, so the
    failsafe's 4 s run on), and the log ends as before.

### Magnetometer calibration

The board's hard and soft iron are params, `MAG_HARD_X`/`_Y`/`_Z` and `MAG_SOFT_XX` … `_YZ`
([config](../../docs/architecture/config.md#magnetometer-calibration)), fitted on the companion
and applied over the link with no rebuild, for the board as it's mounted: fit it in the vehicle,
or on whatever it's fixed to, since nearby steel and magnets move the fit. The fit is in the
board's axes, applied before the board rotation, so it doesn't change with `SENS_BOARD_ROT`. They
default to the bare board's bench fit (`lapwing_drivers::boards::ark_fpv::MAG_CALIBRATION`,
#132), which `params-erase` and QGC's reset to defaults (#229) restore, along with
`SENS_BOARD_ROT` 0 and every other param: refit after either.

1. Run `just pilot --link serial:<port>:921600` and, away from steel and the laptop,
   `cargo run --bin fc_diag -- mag-cal --apply` (`--json` for the data; `--serial <port>`
   without the pilot). Disarmed: it refuses while armed.
2. For its 60 s, turn the board slowly through every orientation: each face up in turn, and
   full yaw turns at a few tilts.
3. It prints the fit's coverage (at least 0.11; a full sphere is 0.33), field strength, and
   residual, and checks the fit: a field from 20 to 70 µT (PX4's bounds) and a residual of at
   most 3.2 µT (ArduPilot's "Relaxed" fit). A fit that passes is set (each param's old and new
   value printed), each echo compared with the value sent, and saved; exit 0. Exit 1: no fit, a
   fit that fails its check, armed, a param rejected (all nine set back to their old values), or
   the save refused; exit 3: the board stopped answering mid-apply (`curl
   http://127.0.0.1:14580/params` shows what it holds).
4. The fit flies at once. The board refuses a `MAG_` param while armed, from any writer
   (QGC included), keeping the value it had. Power the board off and on, then run check 5 above: `fc_diag params`
   reads the record loaded with the nine applied, and the heading reads within 15° of a phone
   compass at north, east, south, and west. Without `--apply`, `mag-cal` only prints the fit and
   its params.

## LEDs

| LED | Meaning |
|---|---|
| Green | Toggles every second: firmware alive |
| Blue | Last second: the loop ran 250 ticks ± 2% (the IMU's clock against the MCU's), none dropped for an overrun, no IMU read failed, no IMU restart. Under `hil`: the loop stepped on a host's frames, no IMU read failed, no IMU restart |
| Red (green toggling) | Last second: the loop rate was off, a tick overran, an IMU read failed, or the IMU was restarted after 10 ms with no data ready |
| Red alone, green stopped | A panic or processor fault in the first 10 s after boot: interrupts off, firmware halted (later, one restarts the board, and `just fc-diag crash` reads it). Also an IMU that didn't answer at boot |

A dim red lit whenever the board has power isn't one of these ([spec sheet](../../docs/hardware/ark-fpv.md#observed)).
