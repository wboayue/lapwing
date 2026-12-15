# BMP388 / BMP390

Bosch barometers, the [ARK FPV](ark-fpv.md)'s barometer. Driver:
`lapwing-drivers::bmp3xx` (#131).

## Identity

| Item | Value | Source |
|---|---|---|
| Parts | BMP388 and BMP390: register-compatible, CHIP_ID (0x00) 0x50 and 0x60 | Bosch BMP388 and BMP390 datasheets |
| I2C address | 0x76 with SDO low (the ARK FPV), 0x77 high | datasheet; [ARK FPV](ark-fpv.md#connections) |

## Configuration

| Register | Value | Why | Source |
|---|---|---|---|
| CMD (0x7E) | 0xB6 soft reset, then 2 ms start-up (the driver waits 5) | a reflash restarts the MCU, not the baro | datasheet |
| NVM_PAR_T1..P11 (0x31..0x45) | 21 bytes, little-endian; each coefficient its register over a power of two (T1 ·2⁸ … P11 /2⁶⁵) | temperature and pressure compensation | datasheet, calibration coefficients and floating-point compensation |
| OSR (0x1C) | temperature log2(factor) in bits 5:3, pressure in 2:0; default ×1 and ×8 | the datasheet's recommended drone settings | datasheet |
| ODR (0x1D) | odr_sel: 200 Hz halved odr_sel times; default 50 Hz | | datasheet |
| PWR_CTRL (0x1B) | 0x33: normal mode (bits 5:4), temperature and pressure on | | datasheet |
| Data, 0x04..0x09 | pressure then temperature, each 24-bit little-endian | | datasheet |
| Measurement time | 234 + (392 + 2020·osr_p) + (163 + 2020·osr_t) µs; must fit in the ODR period or the chip refuses the config | | datasheet, measurement time |

## Observed

| Fact | Value | Source |
|---|---|---|
| Start-up bias | The first second after start-up (×8 pressure, 50 Hz) reads about 25 Pa (2 m) high: a datum taken over it put the board 2.0–2.3 m above itself at rest; skipping it, -0.1 to 0.2 m. The board's `PressureAltitude` skips that second (`SETTLE_READINGS`) | ARK FPV bench 2026-12-11, `fc_diag raw` from boot |
| Warm-up drift | Up about 0.25 m over the first minute at rest | same bench |
| Noise | About ±0.25 m between readings at 50 Hz, ×8 pressure | same bench |
| Tracking | A ~1.3 m raise: raw +1.31 m, the estimator +1.34 m, both flat through a 10 s hold | same bench |
