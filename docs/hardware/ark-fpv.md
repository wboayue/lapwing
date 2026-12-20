# ARK FPV

Flight controller: [ARK FPV](https://arkelectron.com/product/ark-fpv/). Firmware:
[`firmware/ark-fpv`](../../firmware/ark-fpv/README.md). Board bring-up:
[ark-fpv-discovery](https://github.com/wboayue/ark-fpv-discovery).

## Identity

| Item | Value | Source |
|---|---|---|
| MCU | STM32H743II (176-pin; embassy feature `stm32h743ii`), Cortex-M7: the package with ports F, G, and I, which the IMU uses | PX4 `boards/ark/fpv` (`CONFIG_ARCH_CHIP_STM32H743II`) |
| Flash | 2 MB at `0x08000000`: two 1 MB banks of eight 128 KB sectors (bank 2 at `0x0810_0000`); 256-bit flash words, each with a 10-bit ECC. The firmware links into bank 1 alone | RM0433 Rev 9 §4.3.4; `firmware/ark-fpv/memory.x` |
| Silicon revision | V (`DBGMCU_IDC.REV_ID` `0x2003`) | bench 2026-12-19, #148 |
| Stack | 128 KB DTCM at `0x20000000`, alone: an overflow faults rather than overwriting statics | `firmware/ark-fpv/memory.x` |
| Statics | 512 KB AXI SRAM at `0x24000000` (DMA-reachable; DTCM isn't) | `firmware/ark-fpv/memory.x`; RM0433 memory map |
| BDMA buffers | 64 KB SRAM4 at `0x38000000`, the only RAM the BDMA (I2C4's DMA) reaches; a `NOLOAD` section inserted after `.uninit`, since cortex-m-rt zeroes everything up to `__ebss` and a section after `.bss` moves `__ebss` into SRAM4 (startup then faults on the unmapped gap, LEDs dark; bench 2026-12-10) | `firmware/ark-fpv/memory.x`; RM0433 bus matrix; cortex-m-rt `link.x` |

## Connections

| Function | Part | Bus / pin | Source |
|---|---|---|---|
| Status LEDs | red, green, blue | PE3, PE4, PE5; active low | ark-fpv-discovery; bench 2026-12-08 |
| IMU | [IIM-42653](iim-42653.md) | SPI1 (SCK PA5, MISO PG9, MOSI PB5), CS PI9, data-ready PF2 (EXTI); SPI clock 2–16 MHz | board map (#130) |
| Barometer | [BMP388 or BMP390](bmp3xx.md) (register-compatible; ArduPilot names both) | I2C2 (SCL PF1, SDA PF0), address 0x76 | board map (#131) |
| Magnetometer | [IIS2MDC (ArduPilot) or LIS2MDL (Betaflight)](lis2mdl.md): same ST family | I2C4 (SCL PF14, SDA PF15), address 0x1E | board map (#132) |
| GPS port | 6-pin JST-GH | GNSS UART USART1 (FC TX PB6, FC RX PB7), DMA1 stream 2 (TX) and 3 (RX); external compass I2C1 (SCL PB8, SDA PB9) | board map (#129); `firmware/ark-fpv/src/gnss.rs` |
| RC input | | USART6 (TX PC6, RX PC7) | board map (#134) |
| Motors | M1–M4 (bidirectional-capable) | PI0, PH12, PH11, PH10: TIM5 CH4, CH3, CH2, CH1 | board map (#135) |
| Motors | M5–M8 | PI5, PI6, PI7, PI2: TIM8 CH1, CH2, CH3, CH4 | board map (#135) |
| USB | OTG_FS (embassy `USB_OTG_FS`, interrupt `OTG_FS`), PA11 (DM), PA12 (DP); VBUS sense PA9; DFU bootloader `0483:df11` | | ark-fpv-discovery; ArduPilot `hwdef/ARK_FPV/common.inc` (`PA9 VBUS`); bench 2026-12-08 |
| microSD card | socket, no card detect | SDMMC2, 4-bit: CK PD6, CMD PD7, D0 PB14, D1 PB15, D2 PG11, D3 PB4; power switch PC13 (high: on) | PX4 `boards/ark/fpv` `nuttx-config/include/board.h` and defconfig (`CONFIG_STM32H7_SDMMC2`), `GPIO_VDD_3V3_SD_CARD_EN`; ArduPilot `hwdef/ARK_FPV/common.inc` (`VDD_3V3_SD_CARD_EN`); [below](#microsd-card) |

Board map: ark-fpv-discovery `docs/ark-fpv-board.md`, compiled from ArduPilot
`hwdef/ARK_FPV/hwdef.dat` and Betaflight `configs/ARK_FPV/config.h`; where the two disagree, the
row says so.

## Configuration

| Item | Setting | Source |
|---|---|---|
| System clock | HSI 64 MHz / 4 × 50 = 800 MHz VCO, P / 2 = 400 MHz, VOS1; AHB 200 MHz, APB 100 MHz | `firmware/ark-fpv/src/main.rs` (`embassy_config`) |
| SPI1 kernel clock | PLL1_Q, VCO / 8 = 100 MHz | `embassy_config` |
| USB clock | HSI48, CRS-trimmed from USB start-of-frame | `embassy_config` |
| USB device | Full speed (12 Mbit/s), CDC-ACM, 64-byte bulk packets; VID:PID `1209:0001` (pid.codes test ID, as ark-fpv-discovery uses); self-powered; VBUS sensing on (embassy requires it for a board powered other than by the cable) | `firmware/ark-fpv/src/usb.rs`; embassy-usb-synopsys-otg `Config::vbus_detection` |
| USB interrupt | NVIC P13 (`DRIVER_IRQ_PRIORITY`), above the flight task | `firmware/ark-fpv/src/main.rs` |
| CSI | on: the I/O compensation cell needs it | embassy-stm32 `rcc/h.rs` |
| Board axes | Forward along the arrow on the board, right toward the USB edge, down through the component side: each sensor's chip `MOUNT` (`src/imu.rs`, `src/mag.rs`) maps to these. A board mounted another way sets `SENS_BOARD_ROT` (PX4's numbers, read at boot), which turns every IMU and magnetometer reading into the airframe's axes after the chip mount and calibration | `firmware/ark-fpv/README.md` (board rotation); PX4 `SENS_BOARD_ROT`; #843 |
| Flashing | `just fw-flash`: the firmware enters DFU on request (the link's, or a 1200-baud touch of its USB port) with the IWDG armed (~33 s), dfu-util writes one 128 KB sector per call, the last with `:leave`, and the watchdog boots the new firmware. By hand: hold BOOT0 while plugging in (or tap NRST), `dfu-util` to `0x08000000`, then replug | [DFU finding](../findings/ark-fpv-dfu.md); bench 2026-12-11 |
| Flash map | bank 1 sectors 0–7: firmware. Bank 2 sector 5 (`0x081A_0000`) and 6 (`0x081C_0000`): the param store's records A and B. Bank 2 sector 7 (`0x081E_0000`): left free, the [board-debug](../../.claude/skills/board-debug/SKILL.md) fault-record scratch | `firmware/ark-fpv/src/param_store.rs`, `memory.x` |
| Flash erase and program | Reading one bank while the other erases or programs runs on, with no stall (the param store erases bank 2 under the 250 Hz loop: 0 overruns). A 128 KB sector erases in about 2 s at x8 parallelism (max 4 s), 1 s at x64; embassy-stm32 0.6's `write` sets PSIZE to x32 and then clears the control register, so erases after any write run at x8 (reset value: x64). A flash word is programmed once per erase: writing a word not erased can leave an ECC that fails. Endurance 10,000 erase cycles a sector | RM0433 Rev 9 §4.3.7, §4.3.9, §4.9.4 (`FLASH_CR1` reset value); DS12110 Rev 11 §7.3.11 Tables 140, 141 (revision V; the revision Y tables, 43 and 44, give the same values); embassy-stm32 0.6 `flash/h7.rs`; [flash store finding](../findings/ark-fpv-flash-store.md) |
| Flash ECC errors | A word with one wrong bit reads corrected and sets `SNECCERR`; two or more set `DBECCERR` in that bank's `FLASH_SR`, the word's index in `FLASH_ECC_FA` and answer the read with a bus error, which the Cortex-M7 takes as a precise bus fault (`PRECISERR`, `BFAR` the address). Masked by FAULTMASK with `SCB.CCR.BFHFNMIGN` set, the fault is only recorded, so a read can test a word and carry on (`param_store::read_word`) | RM0433 Rev 9 §4.7.7; ARMv7-M Architecture Reference Manual B3.2.8 (CCR); bench 2026-12-19, #148 |
| dfu-util and the param store | `just fw-flash` leaves the param sectors as they are: dfu-util's DfuSe download erases only the pages each element covers (`dfuse_dnload_element` in `dfuse.c`), unless asked to mass-erase (`:mass-erase:force`), which clears the params too | dfu-util 0.11 `src/dfuse.c`; bench 2026-12-19, #148 |
| ROM bootloader | vector table at `0x1FF0_9800`; entered by a jump from `init` before clock setup | AN2606 (STM32H74xxx/75xxx); bench 2026-12-11 |
| Backup registers | RTC backup registers `RTC_BKP0R`–`BKP31R` (`firmware/ark-fpv/src/backup.rs`): a system reset keeps them, and they carry no ECC; reading needs `RCC_APB4ENR.RTCAPBEN`, writing also `PWR_CR1.DBP`. `embassy_stm32::init` resets the backup domain (`RCC_BDCR.BDRST`) when `RCC_BDCR` differs from its config, as after a power-on, so they are read before it. In AXI SRAM a record must be written in aligned 64-bit words, or a reset loses it | RM0433 (RTC backup registers); AN5342; embassy-stm32 0.6 `rcc/bd.rs` `LsConfig::init`; bench 2026-12-11 |
| Backup register map | `BKP0R`: the reboot mark (DFU at the next boot, `reboot.rs`). `BKP1R`–`BKP20R`: the last panic's location (`lapwing_link::diagnostics::PanicLocation::to_words`: magic, line, column, file length, 64 file bytes). `BKP21R`–`BKP30R`: the last processor fault (`FaultRecord::to_words`: magic, frame flag, stacked PC, LR, xPSR, SP, CFSR, HFSR, MMFAR, BFAR). Each record's magic is written last and cleared by the boot that reads it (`crash.rs`). `BKP31R`: the `bench-param-fault` build's next cut (`param_store.rs`) | `firmware/ark-fpv/src/crash.rs` |
| Reset flags | `RCC_RSR`: `PORRSTF`, `BORRSTF`, `PINRSTF`, `SFTRSTF`, `IWDG1RSTF`, `WWDG1RSTF`, `LPWRRSTF` (also `CPURSTF`, `D1RSTF`, `D2RSTF`, unread). Sticky across resets until `RMVF` is set; several set at once: a power-on sets POR, BOR, and PIN, a software reset SFT and PIN (the chip drives NRST on every reset). The firmware reads them first in `init`, then sets and clears `RMVF`, except on the way into DFU, so the watchdog's reset out of DFU still shows SFT beside IWDG1. Cause precedence: power-on, brownout, watchdog, window watchdog, software, low power, pin (`ResetCause::from_flags`) | RM0433 (RCC_RSR); `firmware/ark-fpv/src/crash.rs` |
| Fault handler | `HardFault` (all faults escalate to it: MemManage, BusFault, and UsageFault stay disabled) moves MSP to a 1 KB stack of its own before touching memory, so a fault from a stack that ran off DTCM's bottom is recorded rather than faulting again inside it (a lockup). The stacked frame is read only when SP lies inside DTCM | ARMv7-M ARM (exception entry, lockup); `firmware/ark-fpv/src/crash.rs` |

## microSD card

| Item | Setting | Source |
|---|---|---|
| Bus | SDMMC2 in 4-bit mode at 25 MHz (default speed; PX4 runs it at 24 MHz), 12.5 MHz if a card answers wrong at 25 while it starts; internal pull-ups on CMD and D0–D3, which embassy's driver sets | `firmware/ark-fpv/src/sd_log.rs`; PX4 `boards/ark/fpv` `board.h`; embassy-stm32 0.6 `sdmmc` (`CMD_AF`, `DATA_AF`) |
| Kernel clock | PLL1_Q, 100 MHz (`RCC_D1CCIPR.SDMMCSEL`, its reset value, set explicitly) | `embassy_config`; RM0433 (RCC_D1CCIPR) |
| Power | PC13 high powers the card; the firmware sets it at the log task's start and waits 250 ms before the first command | PX4 `GPIO_VDD_3V3_SD_CARD_EN`; ArduPilot `VDD_3V3_SD_CARD_EN`; `sd_log.rs` |
| Card detect | none: a card is found by starting it (no answer to a command: no card), every 2 s while disarmed | PX4 and ArduPilot name no detect pin; `lapwing_drivers::log_store` |
| DMA | the SDMMC's own IDMA, no DMA stream. It reaches AXI SRAM, not DTCM: the transfer blocks (32 `DataBlock`s, 16 KB, word-aligned) and the command block (`CmdBlock`) are statics, never on the stack | RM0433 (SDMMC IDMA, bus matrix); embassy-stm32 0.6 `sdmmc` |
| Interrupt | SDMMC2 at NVIC P13 (`DRIVER_IRQ_PRIORITY`), set before the driver enables it | `firmware/ark-fpv/src/main.rs` |
| Driver waits | embassy-stm32 0.6's `sdmmc` awaits the data phase but busy-waits on commands, on the card's busy after each write (`CMD13`, with a software timeout), and on `ACMD41` while the card starts (no timeout): the log task runs at RTIC priority 0, below everything | embassy-stm32 0.6 `sdmmc/sd.rs` (`write_block`, `write_blocks`, `acquire`) |
| Transfers | several blocks go in one multi-block command (`CMD18` read, `CMD25` write, each ended by `CMD12`), one block alone in a single-block one (`CMD17`, `CMD24`). The log's data goes 16 KB at a time; single-block writes fall behind the log on this card | embassy-stm32 0.6 `sdmmc/sd.rs` (`read_blocks`, `write_blocks`); `sd_log.rs`; [finding](../findings/ark-fpv-sd-card.md) |
| Card format | FAT32. A card formatted by PX4 (NuttX `mkfatfs`) has no partition table: block 0 is the FAT32 boot sector, which `embedded-sdmmc` can't mount, so the firmware shows it a made-up MBR (`lapwing_drivers::card_layout`). A card formatted with a partition table (a computer's FAT32 format) mounts as it is. Each log takes a run of contiguous free clusters when it opens (`lapwing_drivers::fat_log`) | bench 2026-12-20, #408 |
| Throughput | single-block FAT writes: 267 KB/s flat out over a minute, but slow stretches of seconds to minutes at about 50 KB/s, longest 4 KB write 216 ms. 16 KB multi-block writes: 200 KB/s held for 5 minutes at a tenth of the writer's time, longest 60 ms. 16 KB multi-block reads: 8.2 MB/s. A log's create: 102 ms | [finding](../findings/ark-fpv-sd-card.md) |

## Observed

- A dim red LED stays lit whenever the board has power, apart from the status red: it stays on
  while the firmware holds PE3 off, and the status red shows as a brighter red (bench
  2026-12-08, a scratch firmware cycling PE3/PE4/PE5).
- Bench signals use green and blue: from a few feet away the status red can't be told from the
  dim red, so a code that needs red to read reads wrong (bench 2026-12-10).
- The ROM bootloader's DFU leave (`:leave`, a USB reset, a leave aimed at `Reset`) never runs a
  single instruction of the firmware: the board stays dark until a reset
  ([DFU finding](../findings/ark-fpv-dfu.md), bench 2026-12-11).
- USB enumerates with VBUS sensing on PA9 as `1209:0001` (bench 2026-12-10, macOS
  `/dev/cu.usbmodem*`).
- A software reset with the port open and traffic flowing left the board running (green
  toggling) but off a macOS host's USB about once in 100 reboots, until replugged: 1 in 37
  under a bridge, 1 in 156 under one that closed the lost port at once, 0 in 80 with
  `fc_diag --serial`. A USB soft disconnect (OTG `DCTL.SDIS`) held
  50 ms before the reset brought it back after all 300 (bench 2026-12-11, #852).
- The ROM DFU bootloader uploads flash but not RAM: `dfu-util -U` at an SRAM address fails
  with `SET_ADDRESS not correctly executed` (bench 2026-12-10). A fault record read back without
  a probe goes through flash ([board-debug](../../.claude/skills/board-debug/SKILL.md)).
- A stack overflow into the statics showed as a dark board with no USB device (bench 2026-12-10,
  #829).

- IMU mounting: chip +Y forward, -X right, +Z down. The board's silkscreen arrows mark the
  body frame: X forward, Y right toward the USB edge.
  PX4 `boards/ark/fpv` starts the IIM-42653 with `ROTATION_ROLL_180_YAW_270` after its
  `IIM4265X` driver flips the chip's Y and Z, which composes to this. On the bench, flat read
  roll -1.7° settling to -0.1° (mean -0.7°) and pitch 0.2°; the USB (right) edge raised read
  roll -19°, left wing down, with a negative roll rate (bench 2026-12-10, #130).

## Open

- GPS port pin order: assumed Pixhawk standard (pin 2 FC TX → GPS RX, pin 3 FC RX ← GPS TX);
  ARK's FPV pinout page (#129).
- Magnetometer mounting rotation: PX4 starts the IIS2MDC with no rotation, Betaflight
  `CW180_DEG`; measure on the bench for our axes (#132).
