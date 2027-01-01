//! What any chip has, whatever its vendor. Nothing here knows a chip family:
//! the layers above name their clock domains, events and request lines.
//!
//! New code of this repository.

pub mod device;
pub mod dma;
pub mod irq;
pub mod pin;
pub mod signals;
pub mod time;

pub use device::{I2cDevice, I2cError, I2cFault, I2cRef, SpiDevice, SpiRef, UartByte};
pub use pin::{PinEvent, Wave, WaveEvent};
