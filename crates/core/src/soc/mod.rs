//! What any chip has, whatever its vendor. Nothing here knows a chip family:
//! the layers above name their clock domains, events and request lines.
//!
//! Every public type of the submodules is also re-exported here.
//!
//! New code of this repository.

mod context;
mod core_bus;
pub mod device;
pub mod dma;
pub mod irq;
mod mmio;
pub mod pin;
pub mod signals;
mod state;
pub mod time;

pub use context::{Context, Machine};
pub use core_bus::CoreBus;
pub use device::{I2cDevice, I2cError, I2cFault, I2cRef, SpiDevice, SpiRef, UartByte};
pub use dma::{Beat, FifoOp, Step};
pub use mmio::Mmio;
pub use pin::{PinEvent, Wave, WaveEvent};
pub use signals::{Edge, Signal, SignalQueue};
pub use state::Soc;
pub use time::{ClockRates, ClockTree, Line, Rates};
