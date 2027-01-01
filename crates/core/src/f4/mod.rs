//! STM32F4-family peripheral models (RM0402 for the STM32F412), written for
//! this emulator. The GPIO, USART, TIM, EXTI and RTC models serve other
//! families too and live in [`crate::st`]. The models are strict (every
//! register a model does not implement is reported), clocked from the RCC
//! model through [`crate::st::ClockTree`], and scheduled by event time
//! instead of per-batch ticks.
//!
//! Time is the core's cycle count (one instruction = one cycle at SYSCLK,
//! the timing model of the core). Every model converts cycles into its own
//! clock domain through the clock tree, which keeps one segment per SYSCLK
//! configuration, so a clock switch never rescales time already elapsed.
//!
//! New code of this repository.

mod block;
pub mod rcc;
pub mod flash;
pub mod dma;
pub mod exti;
pub mod i2c;
pub mod spi;
pub mod misc;
pub mod signals;
mod pvd;
mod family;
pub mod adc;
pub mod extra;
#[cfg(test)]
mod tests;

pub use block::Block;
pub(crate) use family::Stm32F4;

pub use crate::soc::device::{I2cDevice, I2cError, I2cFault, I2cRef, SpiDevice, SpiRef, UartByte};
pub use crate::soc::pin::{PinEvent, Wave, WaveEvent};

/// What only the STM32F4 keeps outside the bus borrow.
#[derive(Default)]
pub struct F4Hub {
    /// FLASH_CR.PG: CPU stores into flash program it.
    pub flash_pg: std::cell::Cell<bool>,
}
