use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::test_support::{BusFault, Event, MockDelay, MockI2c, block_on, buffer, log};

// The datasheet's addresses and values, written out so a wrong one in the driver fails here.
const ADDR_CHIP_ID: u8 = 0x00;
const ADDR_DATA_0: u8 = 0x04;
const ADDR_PWR_CTRL: u8 = 0x1B;
const ADDR_OSR: u8 = 0x1C;
const ADDR_ODR: u8 = 0x1D;
const ADDR_NVM_PAR_T1: u8 = 0x31;
const ADDR_CMD: u8 = 0x7E;
const I2C_ADDRESS: u8 = 0x76;

/// A calibration block from its registers' raw values; the rest zero.
#[derive(Default, Clone, Copy)]
struct Nvm {
    t1: u16,
    t2: u16,
    t3: i8,
    p1: i16,
    p2: i16,
    p3: i8,
    p4: i8,
    p5: u16,
    p6: u16,
    p7: i8,
    p8: i8,
    p9: i16,
    p10: i8,
    p11: i8,
}

impl Nvm {
    fn bytes(&self) -> [u8; 21] {
        let mut b = [0; 21];
        b[0..2].copy_from_slice(&self.t1.to_le_bytes());
        b[2..4].copy_from_slice(&self.t2.to_le_bytes());
        b[4] = self.t3.to_le_bytes()[0];
        b[5..7].copy_from_slice(&self.p1.to_le_bytes());
        b[7..9].copy_from_slice(&self.p2.to_le_bytes());
        b[9] = self.p3.to_le_bytes()[0];
        b[10] = self.p4.to_le_bytes()[0];
        b[11..13].copy_from_slice(&self.p5.to_le_bytes());
        b[13..15].copy_from_slice(&self.p6.to_le_bytes());
        b[15] = self.p7.to_le_bytes()[0];
        b[16] = self.p8.to_le_bytes()[0];
        b[17..19].copy_from_slice(&self.p9.to_le_bytes());
        b[19] = self.p10.to_le_bytes()[0];
        b[20] = self.p11.to_le_bytes()[0];
        b
    }
}

/// A block whose terms are round numbers: 32 °C at `RAW_T_32C`, 100 000 Pa of offset, and
/// sensitivities of zero (P1 and P2 sit at their 2¹⁴ bias).
const BASE: Nvm = Nvm {
    // 27 000 · 2⁸ counts.
    t1: 27_000,
    // 2¹⁴ / 2³⁰ = 2⁻¹⁶ °C per count above T1.
    t2: 16_384,
    t3: 0,
    p1: 16_384,
    p2: 16_384,
    p3: 0,
    p4: 0,
    // 12 500 · 2³ Pa.
    p5: 12_500,
    p6: 0,
    p7: 0,
    p8: 0,
    p9: 0,
    p10: 0,
    p11: 0,
};
/// T1 plus 32 · 2¹⁶ counts: 32 °C on `BASE`.
const RAW_T_32C: u32 = 27_000 * 256 + 32 * 65_536;
const RAW_P: u32 = 1 << 20;

#[test]
fn compensates_temperature_through_t1_t2_and_t3() {
    let rows = [
        // (calibration, raw temperature, °C)
        (BASE, RAW_T_32C, 32.0),
        (BASE, 27_000 * 256 - 2 * 65_536, -2.0),
        // T3 adds (2²¹)² · 64 / 2⁴⁸ = 1 °C at 32 °C above T1.
        (Nvm { t3: 64, ..BASE }, RAW_T_32C, 33.0),
        (Nvm { t3: -64, ..BASE }, RAW_T_32C, 31.0),
    ];
    for (nvm, raw_temperature, celsius) in rows {
        let reading = Calibration::from_nvm(&nvm.bytes()).compensate(RAW_P, raw_temperature);
        check!(reading.temperature_c == celsius, "{raw_temperature}");
    }
}

#[test]
fn compensates_pressure_through_each_coefficient() {
    // At 32 °C and 2²⁰ raw counts, each row adds one term to the 100 000 Pa offset.
    let rows = [
        ("base", BASE, 100_000.0),
        // P1 − 2¹⁴ = 1024, over 2²⁰, times 2²⁰ counts.
        ("p1", Nvm { p1: 17_408, ..BASE }, 101_024.0),
        // 512 / 2²⁹ · 32 °C · 2²⁰.
        ("p2", Nvm { p2: 16_896, ..BASE }, 100_032.0),
        // 64 / 2³² · 32² · 2²⁰.
        ("p3", Nvm { p3: 64, ..BASE }, 100_016.0),
        // 64 / 2³⁷ · 32³ · 2²⁰.
        ("p4", Nvm { p4: 64, ..BASE }, 100_016.0),
        // 64 / 2⁶ · 32.
        ("p6", Nvm { p6: 64, ..BASE }, 100_032.0),
        // 64 / 2⁸ · 32².
        ("p7", Nvm { p7: 64, ..BASE }, 100_256.0),
        // 64 / 2¹⁵ · 32³.
        ("p8", Nvm { p8: 64, ..BASE }, 100_064.0),
        // 4096 / 2⁴⁸ · (2²⁰)².
        ("p9", Nvm { p9: 4_096, ..BASE }, 100_016.0),
        ("p9 negative", Nvm { p9: -4_096, ..BASE }, 99_984.0),
        // 64 / 2⁴⁸ · 32 · (2²⁰)².
        ("p10", Nvm { p10: 64, ..BASE }, 100_008.0),
        // 64 / 2⁶⁵ · (2²⁰)³.
        ("p11", Nvm { p11: 64, ..BASE }, 100_002.0),
        ("p11 negative", Nvm { p11: -64, ..BASE }, 99_998.0),
    ];
    for (name, nvm, pascals) in rows {
        let reading = Calibration::from_nvm(&nvm.bytes()).compensate(RAW_P, RAW_T_32C);
        check!(reading.pressure_pa == pascals, "{name}");
    }
}

#[test]
fn measurement_time_follows_the_datasheet_formula() {
    let rows = [
        // 234 + (392 + 2020) + (163 + 2020).
        (Oversampling::X1, Oversampling::X1, 4_829),
        // 234 + (392 + 8 · 2020) + (163 + 2020).
        (Oversampling::X8, Oversampling::X1, 18_969),
        (
            Oversampling::X32,
            Oversampling::X2,
            234 + 392 + 32 * 2_020 + 163 + 2 * 2_020,
        ),
        (
            Oversampling::X2,
            Oversampling::X16,
            234 + 392 + 2 * 2_020 + 163 + 16 * 2_020,
        ),
        (
            Oversampling::X4,
            Oversampling::X4,
            234 + 392 + 4 * 2_020 + 163 + 4 * 2_020,
        ),
    ];
    for (pressure_oversampling, temperature_oversampling, micros) in rows {
        let config = Config {
            odr: Odr::Hz12p5,
            pressure_oversampling,
            temperature_oversampling,
        };
        check!(config.measurement_us() == micros, "{config:?}");
    }
}

#[test]
fn odr_periods_halve_the_rate_each_step() {
    let rows = [
        (Odr::Hz200, 5_000),
        (Odr::Hz100, 10_000),
        (Odr::Hz50, 20_000),
        (Odr::Hz25, 40_000),
        (Odr::Hz12p5, 80_000),
    ];
    for (odr, micros) in rows {
        check!(odr.period_us() == micros);
    }
}

fn chip(log: &crate::test_support::Log, chip_id: u8, nvm: Nvm) -> MockI2c {
    let mut i2c = MockI2c::new(I2C_ADDRESS, log);
    i2c.registers[usize::from(ADDR_CHIP_ID)] = chip_id;
    let at = usize::from(ADDR_NVM_PAR_T1);
    i2c.registers[at..at + 21].copy_from_slice(&nvm.bytes());
    i2c
}

#[test]
fn init_resets_checks_calibrates_and_starts_in_order() {
    let log = log();
    let mut baro = Bmp3xx::new(chip(&log, 0x60, BASE), I2C_ADDRESS, buffer());
    check!(block_on(baro.init(Config::default(), &mut MockDelay(log.clone()))) == Ok(()));
    check!(
        log.borrow().as_slice()
            == [
                Event::Write(ADDR_CMD, 0xB6),
                Event::DelayUs(5_000),
                Event::Read(ADDR_CHIP_ID, 1),
                Event::Read(ADDR_NVM_PAR_T1, 21),
                // Temperature ×1 (bits 5:3), pressure ×8 (bits 2:0).
                Event::Write(ADDR_OSR, 0b000_011),
                // 50 Hz: 200 Hz halved twice.
                Event::Write(ADDR_ODR, 2),
                Event::Write(ADDR_PWR_CTRL, 0x33),
                // One ODR period, for the first measurement.
                Event::DelayUs(20_000),
            ]
    );
    check!(baro.calibration == Calibration::from_nvm(&BASE.bytes()));
}

#[test]
fn init_packs_both_oversamplings() {
    // Temperature in bits 5:3, pressure in bits 2:0, each as log2 of the factor.
    let rows = [
        (Oversampling::X4, Oversampling::X2, 0b001_010),
        (Oversampling::X1, Oversampling::X16, 0b100_000),
        (Oversampling::X32, Oversampling::X1, 0b000_101),
    ];
    for (pressure_oversampling, temperature_oversampling, osr) in rows {
        let config = Config {
            odr: Odr::Hz12p5,
            pressure_oversampling,
            temperature_oversampling,
        };
        let log = log();
        let mut baro = Bmp3xx::new(chip(&log, 0x50, BASE), I2C_ADDRESS, buffer());
        check!(block_on(baro.init(config, &mut MockDelay(log.clone()))) == Ok(()));
        check!(
            baro.release().registers[usize::from(ADDR_OSR)] == osr,
            "{config:?}"
        );
    }
}

#[test]
fn init_accepts_both_parts_and_refuses_others() {
    let rows = [
        (0x50, Ok(())),
        (0x60, Ok(())),
        // No chip (a pulled-up bus), and the BMP280.
        (0xFF, Err(Error::WrongDevice(0xFF))),
        (0x58, Err(Error::WrongDevice(0x58))),
    ];
    for (chip_id, result) in rows {
        let log = log();
        let mut baro = Bmp3xx::new(chip(&log, chip_id, BASE), I2C_ADDRESS, buffer());
        check!(block_on(baro.init(Config::default(), &mut MockDelay(log.clone()))) == result);
        let started = baro.release().registers[usize::from(ADDR_PWR_CTRL)] != 0;
        check!(started == result.is_ok(), "{chip_id:#04x}");
    }
}

#[test]
fn init_refuses_settings_the_odr_cannot_fit_before_touching_the_chip() {
    let rows = [
        // 4829 µs fits in 5000.
        (Odr::Hz200, Oversampling::X1, Oversampling::X1, true),
        // 6849 µs doesn't.
        (Odr::Hz200, Oversampling::X2, Oversampling::X1, false),
        (Odr::Hz50, Oversampling::X8, Oversampling::X1, true),
        (Odr::Hz50, Oversampling::X8, Oversampling::X2, false),
        (Odr::Hz12p5, Oversampling::X32, Oversampling::X2, true),
    ];
    for (odr, pressure_oversampling, temperature_oversampling, fits) in rows {
        let config = Config {
            odr,
            pressure_oversampling,
            temperature_oversampling,
        };
        let log = log();
        let mut baro = Bmp3xx::new(chip(&log, 0x50, BASE), I2C_ADDRESS, buffer());
        let result = block_on(baro.init(config, &mut MockDelay(log.clone())));
        check!(result.is_ok() == fits, "{config:?}");
        if !fits {
            check!(result == Err(Error::OdrTooFast));
            check!(log.borrow().is_empty());
        }
    }
}

#[test]
fn passes_a_bus_fault_on() {
    let log = log();
    let mut i2c = chip(&log, 0x50, BASE);
    i2c.fail = true;
    let mut baro = Bmp3xx::new(i2c, I2C_ADDRESS, buffer());
    let delay = &mut MockDelay(log.clone());
    check!(block_on(baro.init(Config::default(), delay)) == Err(Error::I2c(BusFault)));
    check!(block_on(baro.read()) == Err(Error::I2c(BusFault)));
}

#[test]
fn talks_to_the_address_it_was_given() {
    let log = log();
    let mut baro = Bmp3xx::new(chip(&log, 0x50, BASE), 0x77, buffer());
    let delay = &mut MockDelay(log.clone());
    check!(block_on(baro.init(Config::default(), delay)) == Err(Error::I2c(BusFault)));
}

#[test]
fn read_unpacks_both_24_bit_little_endian_values() {
    // T 2⁻¹⁶ °C per count from zero, pressure 2⁻¹⁰ Pa per count: the raw values show through.
    let nvm = Nvm {
        t1: 0,
        t2: 16_384,
        p1: 16_384 + 1_024,
        p5: 0,
        ..BASE
    };
    let log = log();
    let mut i2c = chip(&log, 0x50, nvm);
    let data = usize::from(ADDR_DATA_0);
    i2c.registers[data..data + 6].copy_from_slice(&[0x56, 0x34, 0x12, 0x0C, 0x0B, 0x0A]);
    let mut baro = Bmp3xx::new(i2c, I2C_ADDRESS, buffer());
    check!(block_on(baro.init(Config::default(), &mut MockDelay(log.clone()))) == Ok(()));
    let Ok(reading) = block_on(baro.read()) else {
        panic!("read failed");
    };
    check!(log.borrow().last() == Some(&Event::Read(ADDR_DATA_0, 6)));
    assert_relative_eq!(reading.pressure_pa, 0x12_3456 as f32 / 1_024.0);
    assert_relative_eq!(reading.temperature_c, 0x0A_0B0C as f32 / 65_536.0);
}
