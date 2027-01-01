//! What a board attaches to a chip's buses and serial lines.

use std::cell::RefCell;
use std::rc::Rc;

use super::Context;

/// An I2C target attached to an I2C controller model.
pub trait I2cDevice {
    /// Address phase. `read` is the R/W bit. Return true to ACK.
    fn start(&mut self, ctx: &dyn Context, read: bool) -> bool;
    /// A byte written by the controller. Return true to ACK.
    fn write(&mut self, ctx: &dyn Context, byte: u8) -> bool;
    /// A byte read by the controller.
    fn read(&mut self, ctx: &dyn Context) -> u8;
    /// STOP condition.
    fn stop(&mut self, _ctx: &dyn Context) {}
}

/// What goes wrong once on an I2C bus, in the middle of a transfer.
/// `I2cError::note`, which sets the status register bit of the ST and GD32
/// controllers, is in `f4`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum I2cError {
    /// Another level on SDA than the one sent: arbitration lost.
    Arbitration,
    /// A START or STOP where none belongs: bus error.
    Misplaced,
}

/// Faults of one I2C bus, set by a test. Without them the bus is as wired.
#[derive(Clone, Copy, Debug, Default)]
pub struct I2cFault {
    /// SCL and SDA. Pulled up outside the chip.
    pub pins: Option<((u8, u8), (u8, u8))>,
    /// A device holds SDA low until it has seen this many clocks more.
    pub held: u32,
    /// The controller takes the free bus for busy, until its software reset.
    pub stuck: bool,
    /// For the next byte of a transfer.
    pub error: Option<I2cError>,
}

/// A device on an SPI controller (full duplex, one byte per transfer).
pub trait SpiDevice {
    fn transfer(&mut self, ctx: &dyn Context, mosi: u8) -> u8;
    /// Chip select driven by the controller itself. Not every controller does.
    fn select(&mut self, _ctx: &dyn Context, _on: bool) {}
}

pub type I2cRef = Rc<RefCell<dyn I2cDevice>>;
pub type SpiRef = Rc<RefCell<dyn SpiDevice>>;

/// A byte on a serial line with the cycle it finished.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartByte {
    pub cycle: u64,
    pub byte: u8,
}
