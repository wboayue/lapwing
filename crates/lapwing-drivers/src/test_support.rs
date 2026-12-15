//! Test doubles shared by the drivers' tests: a register-file I2C bus, a delay, and `block_on`.

extern crate std;

use core::cell::RefCell;
use core::pin::pin;
use core::task::{Context, Poll, Waker};
use std::rc::Rc;
use std::vec::Vec;

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::{ErrorKind, ErrorType, I2c, Operation};

/// Runs a future that never waits: the mocks here complete every call at once.
pub(crate) fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    match future.as_mut().poll(&mut context) {
        Poll::Ready(output) => output,
        Poll::Pending => panic!("a mock future waited"),
    }
}

/// What a device saw, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Event {
    /// A register write.
    Write(u8, u8),
    /// A read from a register, of so many bytes.
    Read(u8, usize),
    DelayUs(u32),
}

pub(crate) type Log = Rc<RefCell<Vec<Event>>>;

#[derive(Debug, PartialEq, Eq)]
pub(crate) struct BusFault;

impl embedded_hal_async::i2c::Error for BusFault {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

/// A device as a register file at one address: writes land in it, reads come from it.
/// `on_write` lets a test model a chip's reaction to a write; `on_read` to a read.
pub(crate) struct MockI2c {
    pub(crate) address: u8,
    pub(crate) registers: [u8; 128],
    pub(crate) log: Log,
    pub(crate) fail: bool,
    pub(crate) on_write: fn(&mut [u8; 128], u8, u8),
    pub(crate) on_read: fn(&mut [u8; 128], u8),
}

impl MockI2c {
    pub(crate) fn new(address: u8, log: &Log) -> Self {
        Self {
            address,
            registers: [0; 128],
            log: Rc::clone(log),
            fail: false,
            on_write: |_, _, _| {},
            on_read: |_, _| {},
        }
    }
}

impl ErrorType for MockI2c {
    type Error = BusFault;
}

impl I2c for MockI2c {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), BusFault> {
        if self.fail || address != self.address {
            return Err(BusFault);
        }
        let mut pointer = 0usize;
        for operation in operations {
            match operation {
                Operation::Write([register]) => pointer = usize::from(*register),
                Operation::Write([register, value]) => {
                    self.registers[usize::from(*register)] = *value;
                    self.log.borrow_mut().push(Event::Write(*register, *value));
                    (self.on_write)(&mut self.registers, *register, *value);
                }
                Operation::Read(buffer) => {
                    let register = u8::try_from(pointer).unwrap_or(u8::MAX);
                    (self.on_read)(&mut self.registers, register);
                    buffer.copy_from_slice(&self.registers[pointer..pointer + buffer.len()]);
                    self.log
                        .borrow_mut()
                        .push(Event::Read(register, buffer.len()));
                }
                Operation::Write(other) => panic!("the drivers don't write {other:?}"),
            }
        }
        Ok(())
    }
}

pub(crate) struct MockDelay(pub(crate) Log);

impl DelayNs for MockDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().push(Event::DelayUs(ns / 1_000));
    }

    async fn delay_us(&mut self, us: u32) {
        self.0.borrow_mut().push(Event::DelayUs(us));
    }

    async fn delay_ms(&mut self, ms: u32) {
        self.0.borrow_mut().push(Event::DelayUs(ms * 1_000));
    }
}

/// A fresh event log.
pub(crate) fn log() -> Log {
    Rc::new(RefCell::new(Vec::new()))
}

/// A bus buffer for a test, as the firmware's static one.
pub(crate) fn buffer<const N: usize>() -> &'static mut [u8; N] {
    std::boxed::Box::leak(std::boxed::Box::new([0; N]))
}
