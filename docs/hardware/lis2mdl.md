# LIS2MDL / IIS2MDC

ST 3-axis magnetometers: the [ARK FPV](ark-fpv.md)'s onboard magnetometer, and the [ARK SAM
GPS](ark-sam-gps.md)'s IIS2MDC. Driver: `stable-flight-drivers::lis2mdl` (#132).

## Identity

| Item | Value | Source |
|---|---|---|
| Parts | LIS2MDL (Betaflight's name) and IIS2MDC (ArduPilot's): same die and register map | ST datasheets |
| WHO_AM_I (0x4F) | 0x40 for both: the ID can't tell them apart | ST `lis2mdl-pid` `lis2mdl_reg.h` |
| I2C address | 0x1E, fixed | datasheet |

## Configuration

| Register | Value | Why | Source |
|---|---|---|---|
| CFG_REG_A (0x60) | SOFT_RST (bit 5), then poll until the chip clears it | configuring before it clears lets the reset wipe the mode back to idle | ark-fpv-discovery's driver |
| CFG_REG_C (0x62) | 0x10: block data update | a value's two bytes come from one conversion | datasheet |
| CFG_REG_B (0x61) | 0x02: offset cancellation | | datasheet; ST `lis2mdl-pid` example |
| CFG_REG_A (0x60) | COMP_TEMP_EN (bit 7), ODR bits 3:2 (10, 20, 50, 100 Hz), MD 00 continuous; written last, read back | | datasheet |
| Data, 0x68..0x6D | X, Y, Z, each little-endian `i16`; 1.5 mG (0.15 µT) a count | | ST `lis2mdl-pid` `lis2mdl_from_lsb_to_mgauss` |
| Axes | left-handed as the datasheet draws them: the driver negates Z for a right-handed frame | a rotation can't map a mirror image onto the body | PX4 `iis2mdc` and ArduPilot `AP_Compass_IIS2MDC`, both negating Z alone |

## Observed

- The first continuous-mode write after a reset often doesn't take: MD reads back idle and the
  outputs freeze. Writing it again until it reads back continuous works (ark-fpv-discovery's
  driver); the driver gives up after 10 tries.
- On the ARK FPV's I2C4, the first transfer straight after the bus is set up (WHO_AM_I) is
  NACKed at every boot, cold or after NRST; waiting 20 ms first clears it (bench 2026-12-11, a
  debug build reporting the failed step). I2C2's barometer doesn't show it.
- After a START straight into a STOP with no clock between (a void message, which NXP UM10204
  forbids), the chip NACKs its next transfer however long the bus then idles; the transfer
  after that succeeds. A START, one SCL pulse, and a STOP don't upset it, as PX4's NuttX
  `stm32_i2c_reset` sends them (bench 2026-12-14, `bench-bus-stall` builds reporting the failed
  step, #849). I2C2's barometer takes either.
- On the bare ARK FPV (bench 2026-12-11, `fc_diag mag-cal`, two 60 s runs): the board's hard
  iron is about (−27, −56, −12) µT in the driver's axes, repeating within 1.1 µT per axis between
  runs; soft iron within 6% of identity; residual 0.75 and 2.7 µT against a 45 µT field.
- Calibrated, level, and turned by hand: north reads X+, east Y−, and down Z+ (Z− inverted),
  so the board needs no rotation. Once converged, the estimator's heading tracks the turn within
  2° held and 9° turning at about 36°/s. On the desk, near the laptop, the same board reads
  67 µT: steel and electronics within a foot or so bend the field.
