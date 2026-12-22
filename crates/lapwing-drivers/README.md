# lapwing-drivers

`no_std` sensor drivers for Lapwing boards. Unpublished.

Each driver sets its part up and turns registers into SI readings over an
[`embedded-hal`](https://docs.rs/embedded-hal/1) bus, so it runs on any board's HAL and is
tested on the host against a mock bus. Board crates only wire pins, interrupts, and timing
(AGENTS.md, **Layout**).

| Item | What |
|---|---|
| `iim42653` | TDK InvenSense IIM-42653 gyro and accelerometer on SPI: reset, identity check, ±2000 °/s and ±16 g at 200 Hz to 1 kHz, data-ready latched on INT1, readings in the chip's axes ([spec sheet](../../docs/hardware/iim-42653.md)) |
| `bmp3xx` | Bosch BMP388 and BMP390 barometers on async I2C: reset, chip ID, factory calibration, normal mode, compensated Pa and °C ([spec sheet](../../docs/hardware/bmp3xx.md)) |
| `lis2mdl` | ST LIS2MDL and IIS2MDC magnetometers on async I2C: reset, continuous mode checked until it takes, µT in the chip's X and Y with Z negated (the chip is left-handed) ([spec sheet](../../docs/hardware/lis2mdl.md)) |
| `ubx` | u-blox's UBX protocol: a byte-at-a-time frame parser (NAV-PVT into a `GnssSample`, ACK, checksum and false-sync counts) and a CFG-VALSET encoder that checks each value's width against its key |
| `ublox_m10` | u-blox M10 receivers (SAM-M10Q) on an async UART: sets UBX-only NAV-PVT, rate, dynamic model, and constellations in RAM, waits for each acknowledgement, then reads solutions ([spec sheet](../../docs/hardware/ark-sam-gps.md)) |
| `PressureAltitude` | Height above the pressure where the board booted (standard atmosphere) |
| `MagCalibration` | Hard- and soft-iron correction in the board's axes (re-exported from core `estimation::mag_calibration`, where `Mounted` applies it as the `MAG_` params) |
| `boards` | Each board's own defaults, host-tested: `ark_fpv`'s magnetometer mounting (`MAG_MOUNT`), its bench fit (`MAG_CALIBRATION`, the `MAG_` params' default), and `mount_config()` |
| `AxisMap` | A sensor's mounting: which of its axes points forward, right, and down. Refuses a mirror image (re-exported from core `estimation::mount`) |
| `ImuAverage` | Averages every N IMU samples into one, for a loop slower than the IMU |
| `flash_store` | Two flash records, A and B: a record's 32-byte header (magic, version, sequence, length, CRC-32s) and payload, written header last; the boot picks the newest valid, so a write cut short leaves the record before it |
| `param_image` | A board's params as a record's payload: those changed from the defaults, by name; applied back through `set_param`, counting names unknown and values refused |
| `param_store` | A board's param store over its flash (`RecordFlash`: read a word, erase, program): loads the newest record at boot, starts a save or erase between ticks (refused while armed or busy), and runs it, finding where to write from the sectors themselves; a power cut anywhere leaves the record before it |
| `log_store` | A board's on-board flight log over a card (`LogMedia`: probe, create, append, sync, close a file in `/LOGS`) from the bytes the flight loop queues (`LogSource`, the link's log ring): probes only while disarmed, one file per arming numbered from the highest present (`L0000042.LOG`), synced every second, padded to a 512-byte block at disarm; a missing, full, or failing card closes the source until the next disarmed probe |
| `fat_log` | `log_store`'s card on a FAT32 volume (`FatLog`, over a board's `Card`: an `embedded-sdmmc` block device that starts itself): the library mounts the volume and keeps `/LOGS`; each log's data goes into a run of contiguous free clusters found by the disarmed probe and reserved at create, which reads only the run's FAT entries (512 MiB, else the longest of at least 16 MiB; none that long: full), in 16 KB multi-block writes, its size in the directory entry at each sync, the chain trimmed to the clusters used at close. A power cut leaves the file as its last sync |
| `card_layout` | A card formatted with no partition table (PX4's NuttX `mkfatfs`: a FAT32 boot sector at block 0), shown to a FAT library that mounts only through an MBR with one made up: one FAT32 partition from block 1, block `n` the card's `n - 1`; a partitioned card's blocks pass through |
| `SamplePeriod` | The loop's real period when a sensor's clock paces it, measured against the MCU's and smoothed, for `dt` |

## Usage

On each data-ready interrupt, read the IMU, map it into the body frame, and hand the loop the
mean of the samples since its last tick:

```rust
use lapwing_drivers::iim42653::{Iim42653, Odr};
use lapwing_drivers::{AxisMap, ImuAverage, SignedAxis};

/// The chip's +X right, +Y forward, +Z up (an example; measure the board's).
const MOUNT: AxisMap = AxisMap::new(SignedAxis::PosY, SignedAxis::PosX, SignedAxis::NegZ);

let mut imu = Iim42653::new(spi);
imu.init(Odr::Hz1000, &mut delay)?;
let mut average = ImuAverage::new(4); // 1 kHz into a 250 Hz loop

// In the data-ready interrupt:
if let Some(sample) = average.push(imu.read()?.to_body(&MOUNT)) {
    // Run a flight-loop tick on `sample`.
}
```

`read` acknowledges the latched interrupt: call it on every edge, or INT1 stays high and no
edge comes again.

The I2C drivers are async (AGENTS.md: bus I/O is non-blocking) and move every byte through a
buffer the caller hands in, sized by each module's `BUS_BUFFER_BYTES`. On a board whose stack
isn't reachable by DMA (the ARK FPV's DTCM), place that buffer where DMA reaches.

## Testing

`cargo test -p lapwing-drivers`: each driver against a mock bus that acts as the chip's
register file, checking the init sequence, the identity check, bus faults, and the scaling at
zero, one count, and full scale; the UBX codec against frames checksummed in the tests, and the
M10 driver against a scripted UART.
