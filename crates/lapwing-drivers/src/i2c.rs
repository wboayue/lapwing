//! Register access on an async I2C bus, through one buffer the caller places where DMA reaches.

use embedded_hal_async::i2c::I2c;

/// A device's registers at one I2C address.
///
/// Every transfer goes through `buffer`, never the stack: on boards whose stack sits in memory
/// DMA can't reach (the ARK FPV's DTCM), the caller places the buffer where it can.
pub(crate) struct Registers<'b, I> {
    i2c: I,
    address: u8,
    buffer: &'b mut [u8],
}

impl<'b, I: I2c> Registers<'b, I> {
    pub(crate) fn new(i2c: I, address: u8, buffer: &'b mut [u8]) -> Self {
        Self {
            i2c,
            address,
            buffer,
        }
    }

    pub(crate) async fn write(&mut self, register: u8, value: u8) -> Result<(), I::Error> {
        self.buffer[0] = register;
        self.buffer[1] = value;
        self.i2c.write(self.address, &self.buffer[..2]).await
    }

    /// Reads `length` registers from `register` on (the device steps through them).
    pub(crate) async fn read(&mut self, register: u8, length: usize) -> Result<&[u8], I::Error> {
        self.buffer[0] = register;
        let (command, data) = self.buffer.split_at_mut(1);
        self.i2c
            .write_read(self.address, command, &mut data[..length])
            .await?;
        Ok(&data[..length])
    }

    pub(crate) async fn read_one(&mut self, register: u8) -> Result<u8, I::Error> {
        Ok(self.read(register, 1).await?[0])
    }

    #[cfg(test)]
    pub(crate) fn release(self) -> I {
        self.i2c
    }
}
