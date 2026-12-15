extern crate std;

use core::cell::RefCell;
use std::vec::Vec;

use approx::assert_relative_eq;
use assert2::check;
use embedded_hal::spi::{ErrorKind, ErrorType, Operation};

use super::*;

// The datasheet's bank-0 addresses, written out so a wrong address in the driver fails here.
const ADDR_DEVICE_CONFIG: u8 = 0x11;
const ADDR_INT_CONFIG: u8 = 0x14;
const ADDR_TEMP_DATA1: u8 = 0x1D;
const ADDR_INT_STATUS: u8 = 0x2D;
const ADDR_PWR_MGMT0: u8 = 0x4E;
const ADDR_GYRO_CONFIG0: u8 = 0x4F;
const ADDR_ACCEL_CONFIG0: u8 = 0x50;
const ADDR_GYRO_ACCEL_CONFIG0: u8 = 0x52;
const ADDR_INT_CONFIG1: u8 = 0x64;
const ADDR_INT_SOURCE0: u8 = 0x65;
const ADDR_WHO_AM_I: u8 = 0x75;
const ADDR_REG_BANK_SEL: u8 = 0x76;
/// Set in the address byte of a read.
const READ_BIT: u8 = 0x80;
/// The IIM-42653's WHO_AM_I.
const IIM42653_ID: u8 = 0x56;

/// What the chip saw, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Event {
    Write(u8, u8),
    /// A read from a register, of so many bytes.
    Read(u8, usize),
    DelayUs(u32),
}

/// The chip as a register file: writes land in it, reads come from it.
struct MockSpi<'a> {
    registers: [u8; 128],
    log: &'a RefCell<Vec<Event>>,
    fail: bool,
}

impl<'a> MockSpi<'a> {
    fn new(log: &'a RefCell<Vec<Event>>) -> Self {
        let mut registers = [0; 128];
        registers[usize::from(ADDR_WHO_AM_I)] = IIM42653_ID;
        Self {
            registers,
            log,
            fail: false,
        }
    }

    /// One burst of sensor data, in counts.
    fn with_data(mut self, temperature: i16, accel: [i16; 3], gyro: [i16; 3]) -> Self {
        let counts = [
            temperature,
            accel[0],
            accel[1],
            accel[2],
            gyro[0],
            gyro[1],
            gyro[2],
        ];
        for (i, count) in counts.into_iter().enumerate() {
            let at = usize::from(ADDR_TEMP_DATA1) + 2 * i;
            self.registers[at..at + 2].copy_from_slice(&count.to_be_bytes());
        }
        self
    }
}

#[derive(Debug, PartialEq, Eq)]
struct BusFault;

impl embedded_hal::spi::Error for BusFault {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

impl ErrorType for MockSpi<'_> {
    type Error = BusFault;
}

impl SpiDevice for MockSpi<'_> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), BusFault> {
        if self.fail {
            return Err(BusFault);
        }
        for operation in operations {
            match operation {
                Operation::Write([register, value]) => {
                    self.registers[usize::from(*register)] = *value;
                    self.log.borrow_mut().push(Event::Write(*register, *value));
                }
                Operation::TransferInPlace(buffer) => {
                    check!(buffer[0] & READ_BIT == READ_BIT, "a transfer is a read");
                    let start = usize::from(buffer[0] & !READ_BIT);
                    let length = buffer.len() - 1;
                    buffer[1..].copy_from_slice(&self.registers[start..start + length]);
                    self.log
                        .borrow_mut()
                        .push(Event::Read(buffer[0] & !READ_BIT, length));
                }
                other => panic!("the driver doesn't use {other:?}"),
            }
        }
        Ok(())
    }
}

struct MockDelay<'a>(&'a RefCell<Vec<Event>>);

impl DelayNs for MockDelay<'_> {
    fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().push(Event::DelayUs(ns / 1_000));
    }

    fn delay_us(&mut self, us: u32) {
        self.0.borrow_mut().push(Event::DelayUs(us));
    }
}

#[test]
fn init_resets_checks_and_configures_in_order() {
    let log = RefCell::new(Vec::new());
    let mut imu = Iim42653::new(MockSpi::new(&log));
    check!(imu.init(Odr::Hz1000, &mut MockDelay(&log)) == Ok(()));
    check!(
        log.into_inner()
            == [
                // Bank 0 before the reset: DEVICE_CONFIG is in bank 0.
                Event::Write(ADDR_REG_BANK_SEL, 0x00),
                Event::Write(ADDR_DEVICE_CONFIG, 0x01),
                Event::DelayUs(2_000),
                Event::Read(ADDR_WHO_AM_I, 1),
                Event::Write(ADDR_ACCEL_CONFIG0, 0x26),
                Event::Write(ADDR_GYRO_CONFIG0, 0x26),
                Event::Write(ADDR_GYRO_ACCEL_CONFIG0, 0x11),
                Event::Write(ADDR_INT_CONFIG, 0x07),
                Event::Write(ADDR_INT_CONFIG1, 0x00),
                Event::Write(ADDR_INT_SOURCE0, 0x08),
                Event::Write(ADDR_PWR_MGMT0, 0x0F),
            ]
    );
}

#[test]
fn init_sets_the_rate_and_range_for_each_odr() {
    // FS_SEL 001 (±2000 dps, ±16 g) in bits 7:5, the datasheet's ODR code in bits 3:0.
    let rows = [
        (Odr::Hz200, 200, 0x27),
        (Odr::Hz500, 500, 0x2F),
        (Odr::Hz1000, 1_000, 0x26),
    ];
    for (odr, hz, config) in rows {
        let log = RefCell::new(Vec::new());
        let mut imu = Iim42653::new(MockSpi::new(&log));
        check!(imu.init(odr, &mut MockDelay(&log)) == Ok(()));
        let registers = imu.release().registers;
        check!(odr.hz() == hz);
        check!(
            registers[usize::from(ADDR_ACCEL_CONFIG0)] == config,
            "{odr:?}"
        );
        check!(
            registers[usize::from(ADDR_GYRO_CONFIG0)] == config,
            "{odr:?}"
        );
    }
}

#[test]
fn init_refuses_another_part_and_leaves_it_off() {
    // No chip (a floating MISO), and the ICM-42688-P.
    for who_am_i in [0x00, 0xFF, 0x47] {
        let log = RefCell::new(Vec::new());
        let mut spi = MockSpi::new(&log);
        spi.registers[usize::from(ADDR_WHO_AM_I)] = who_am_i;
        let mut imu = Iim42653::new(spi);
        check!(imu.init(Odr::Hz1000, &mut MockDelay(&log)) == Err(Error::WrongDevice(who_am_i)));
        check!(imu.release().registers[usize::from(ADDR_PWR_MGMT0)] == 0);
    }
}

#[test]
fn passes_a_bus_fault_on() {
    let log = RefCell::new(Vec::new());
    let mut spi = MockSpi::new(&log);
    spi.fail = true;
    let mut imu = Iim42653::new(spi);
    check!(imu.init(Odr::Hz1000, &mut MockDelay(&log)) == Err(Error::Spi(BusFault)));
    check!(imu.read() == Err(Error::Spi(BusFault)));
}

#[test]
fn read_acknowledges_the_interrupt_then_reads_the_burst() {
    let log = RefCell::new(Vec::new());
    let mut imu = Iim42653::new(MockSpi::new(&log));
    check!(imu.read().is_ok());
    check!(
        log.into_inner()
            == [
                Event::Read(ADDR_INT_STATUS, 1),
                Event::Read(ADDR_TEMP_DATA1, 14)
            ]
    );
}

#[test]
fn read_scales_counts_to_si() {
    let g = GRAVITY;
    let radps_per_count = PI / 180.0 / 16.384;
    let rows = [
        // (accel counts, gyro counts, specific force m/s², gyro rad/s)
        ([0, 0, 0], [0, 0, 0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        // 1 g on each axis in turn; 2000 °/s is 34.9 rad/s.
        (
            [2048, 0, 0],
            [16_384, 0, 0],
            [g, 0.0, 0.0],
            [1000.0 * PI / 180.0, 0.0, 0.0],
        ),
        (
            [0, -2048, 0],
            [0, -32_768, 0],
            [0.0, -g, 0.0],
            [0.0, -2000.0 * PI / 180.0, 0.0],
        ),
        // Full scale and one count.
        (
            [0, 0, 32_767],
            [0, 0, 1],
            [0.0, 0.0, 32_767.0 / 2048.0 * g],
            [0.0, 0.0, radps_per_count],
        ),
        (
            [-32_768, 1, -1],
            [-1, 1, 32_767],
            [-16.0 * g, g / 2048.0, -g / 2048.0],
            [
                -radps_per_count,
                radps_per_count,
                32_767.0 * radps_per_count,
            ],
        ),
    ];
    for (accel, gyro, specific_force_mps2, gyro_radps) in rows {
        let log = RefCell::new(Vec::new());
        let mut imu = Iim42653::new(MockSpi::new(&log).with_data(0, accel, gyro));
        let Ok(reading) = imu.read() else {
            panic!("read failed");
        };
        assert_relative_eq!(
            reading.specific_force_mps2,
            Vec3::from(specific_force_mps2),
            max_relative = 1e-6
        );
        assert_relative_eq!(
            reading.gyro_radps,
            Vec3::from(gyro_radps),
            max_relative = 1e-6
        );
    }
}

#[test]
fn read_scales_the_temperature() {
    // 25 °C at zero, 132.48 counts per °C.
    let rows = [(0, 25.0), (1_325, 25.0 + 1_325.0 / 132.48), (-3_312, 0.0)];
    for (counts, celsius) in rows {
        let log = RefCell::new(Vec::new());
        let mut imu = Iim42653::new(MockSpi::new(&log).with_data(counts, [0; 3], [0; 3]));
        let Ok(reading) = imu.read() else {
            panic!("read failed");
        };
        assert_relative_eq!(reading.temperature_c, celsius, epsilon = 1e-3);
    }
}

#[test]
fn to_body_maps_both_vectors_through_the_mount() {
    use crate::SignedAxis;
    // +X right, +Y forward, +Z up; still and level, yawing right.
    let mount = AxisMap::new(SignedAxis::PosY, SignedAxis::PosX, SignedAxis::NegZ);
    let reading = Reading {
        gyro_radps: Vec3::new(0.0, 0.0, -0.5),
        specific_force_mps2: Vec3::new(0.0, 0.0, GRAVITY),
        temperature_c: 30.0,
    };
    let body = reading.to_body(&mount);
    check!(body.gyro_radps == Vec3::new(0.0, 0.0, 0.5));
    check!(body.specific_force_mps2 == Vec3::new(0.0, 0.0, -GRAVITY));
}
