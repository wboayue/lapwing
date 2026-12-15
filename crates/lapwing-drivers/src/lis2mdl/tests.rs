use approx::assert_relative_eq;
use assert2::check;

use super::*;
use crate::test_support::{BusFault, Event, Log, MockDelay, MockI2c, block_on, buffer, log};

// ST's addresses and values, written out so a wrong one in the driver fails here.
const ADDR_WHO_AM_I: u8 = 0x4F;
const ADDR_CFG_REG_A: u8 = 0x60;
const ADDR_CFG_REG_B: u8 = 0x61;
const ADDR_CFG_REG_C: u8 = 0x62;
const ADDR_OUTX_L_REG: u8 = 0x68;
const I2C_ADDRESS: u8 = 0x1E;

// Scratch registers the mock chip keeps its state in (unused by the part).
/// CFG_REG_A reads left before a soft reset finishes.
const RESET_READS_LEFT: usize = 0x00;
/// Mode writes left that the chip drops, staying idle.
const MODE_WRITES_DROPPED: usize = 0x01;

const IDLE: u8 = 0b11;

/// A LIS2MDL whose soft reset takes `reset_reads` CFG_REG_A reads to finish and which drops
/// its first `dropped_mode_writes` mode writes, as the part does.
fn chip(log: &Log, reset_reads: u8, dropped_mode_writes: u8) -> MockI2c {
    let mut i2c = MockI2c::new(I2C_ADDRESS, log);
    i2c.registers[usize::from(ADDR_WHO_AM_I)] = 0x40;
    i2c.registers[usize::from(ADDR_CFG_REG_A)] = IDLE;
    i2c.registers[RESET_READS_LEFT] = reset_reads;
    i2c.registers[MODE_WRITES_DROPPED] = dropped_mode_writes;
    i2c.on_write = |registers, register, value| {
        if register != ADDR_CFG_REG_A {
            return;
        }
        let config = &mut registers[usize::from(ADDR_CFG_REG_A)];
        if value & 0x20 != 0 {
            *config = 0x20 | IDLE;
        } else if registers[MODE_WRITES_DROPPED] > 0 {
            registers[MODE_WRITES_DROPPED] -= 1;
            registers[usize::from(ADDR_CFG_REG_A)] = value | IDLE;
        }
    };
    i2c.on_read = |registers, register| {
        let config = usize::from(ADDR_CFG_REG_A);
        if register != ADDR_CFG_REG_A || registers[config] & 0x20 == 0 {
            return;
        }
        if registers[RESET_READS_LEFT] == 0 {
            registers[config] &= !0x20;
        } else {
            registers[RESET_READS_LEFT] -= 1;
        }
    };
    i2c
}

#[test]
fn init_checks_resets_and_starts_in_order() {
    let log = log();
    let mut mag = Lis2mdl::new(chip(&log, 0, 0), buffer());
    check!(block_on(mag.init(Odr::Hz50, &mut MockDelay(log.clone()))) == Ok(()));
    check!(
        log.borrow().as_slice()
            == [
                Event::Read(ADDR_WHO_AM_I, 1),
                Event::Write(ADDR_CFG_REG_A, 0x20),
                Event::DelayUs(2_000),
                Event::Read(ADDR_CFG_REG_A, 1),
                Event::Write(ADDR_CFG_REG_C, 0x10),
                Event::Write(ADDR_CFG_REG_B, 0x02),
                // Temperature compensation, 50 Hz (10 in bits 3:2), continuous.
                Event::Write(ADDR_CFG_REG_A, 0x88),
                Event::DelayUs(10_000),
                Event::Read(ADDR_CFG_REG_A, 1),
            ]
    );
}

#[test]
fn init_sets_each_odr() {
    // (rate, its Hz, CFG_REG_A with temperature compensation and continuous mode)
    let rows = [
        (Odr::Hz10, 10, 0x80),
        (Odr::Hz20, 20, 0x84),
        (Odr::Hz50, 50, 0x88),
        (Odr::Hz100, 100, 0x8C),
    ];
    for (odr, hz, config) in rows {
        check!(odr.hz() == hz);
        let log = log();
        let mut mag = Lis2mdl::new(chip(&log, 0, 0), buffer());
        check!(block_on(mag.init(odr, &mut MockDelay(log.clone()))) == Ok(()));
        check!(
            mag.release().registers[usize::from(ADDR_CFG_REG_A)] == config,
            "{odr:?}"
        );
    }
}

#[test]
fn init_waits_out_a_slow_reset_before_configuring() {
    let log = log();
    let mut mag = Lis2mdl::new(chip(&log, 3, 0), buffer());
    check!(block_on(mag.init(Odr::Hz50, &mut MockDelay(log.clone()))) == Ok(()));
    let polls = log
        .borrow()
        .iter()
        .take_while(|event| **event != Event::Write(ADDR_CFG_REG_C, 0x10))
        .filter(|event| **event == Event::Read(ADDR_CFG_REG_A, 1))
        .count();
    check!(polls == 4);
}

#[test]
fn init_gives_up_on_a_reset_that_never_finishes() {
    let rows = [
        (9, Ok(())),
        (10, Err(Error::ResetTimeout)),
        (u8::MAX, Err(Error::ResetTimeout)),
    ];
    for (reset_reads, result) in rows {
        let log = log();
        let mut mag = Lis2mdl::new(chip(&log, reset_reads, 0), buffer());
        check!(
            block_on(mag.init(Odr::Hz50, &mut MockDelay(log.clone()))) == result,
            "{reset_reads}"
        );
    }
}

#[test]
fn init_retries_continuous_mode_until_it_takes() {
    let rows = [
        (0, Ok(())),
        (1, Ok(())),
        (9, Ok(())),
        (10, Err(Error::ModeNotLatched)),
        (u8::MAX, Err(Error::ModeNotLatched)),
    ];
    for (dropped, result) in rows {
        let log = log();
        let mut mag = Lis2mdl::new(chip(&log, 0, dropped), buffer());
        check!(
            block_on(mag.init(Odr::Hz50, &mut MockDelay(log.clone()))) == result,
            "{dropped}"
        );
        let mode_writes = log
            .borrow()
            .iter()
            .filter(|e| **e == Event::Write(ADDR_CFG_REG_A, 0x88))
            .count();
        check!(mode_writes == usize::from(dropped.min(9)) + 1, "{dropped}");
    }
}

#[test]
fn init_refuses_another_part_and_leaves_it_alone() {
    for who_am_i in [0x00, 0xFF, 0x3D] {
        let log = log();
        let mut i2c = chip(&log, 0, 0);
        i2c.registers[usize::from(ADDR_WHO_AM_I)] = who_am_i;
        let mut mag = Lis2mdl::new(i2c, buffer());
        check!(
            block_on(mag.init(Odr::Hz50, &mut MockDelay(log.clone())))
                == Err(Error::WrongDevice(who_am_i))
        );
        check!(log.borrow().as_slice() == [Event::Read(ADDR_WHO_AM_I, 1)]);
    }
}

#[test]
fn passes_a_bus_fault_on() {
    let log = log();
    let mut i2c = chip(&log, 0, 0);
    i2c.fail = true;
    let mut mag = Lis2mdl::new(i2c, buffer());
    check!(block_on(mag.init(Odr::Hz50, &mut MockDelay(log.clone()))) == Err(Error::I2c(BusFault)));
    check!(block_on(mag.read()) == Err(Error::I2c(BusFault)));
}

#[test]
fn read_scales_little_endian_counts_to_microtesla_with_z_negated() {
    let rows = [
        // (X, Y, Z counts, µT along X, Y, and -Z: the chip's left-handed axes made right-handed)
        ([0, 0, 0], [0.0, 0.0, 0.0]),
        // 1.5 mG = 0.15 µT a count; the Earth's ~50 µT is about 333 counts.
        ([1, -1, 333], [0.15, -0.15, -49.95]),
        (
            [i16::MAX, i16::MIN, 0x0102],
            [32_767.0 * 0.15, -32_768.0 * 0.15, -258.0 * 0.15],
        ),
        ([0, 0, i16::MIN], [0.0, 0.0, 32_768.0 * 0.15]),
    ];
    for (counts, field_ut) in rows {
        let log = log();
        let mut i2c = chip(&log, 0, 0);
        for (axis, count) in counts.into_iter().enumerate() {
            let at = usize::from(ADDR_OUTX_L_REG) + 2 * axis;
            i2c.registers[at..at + 2].copy_from_slice(&count.to_le_bytes());
        }
        let mut mag = Lis2mdl::new(i2c, buffer());
        let Ok(reading) = block_on(mag.read()) else {
            panic!("read failed");
        };
        check!(log.borrow().as_slice() == [Event::Read(ADDR_OUTX_L_REG, 6)]);
        assert_relative_eq!(reading, Vec3::from(field_ut), max_relative = 1e-6);
    }
}
