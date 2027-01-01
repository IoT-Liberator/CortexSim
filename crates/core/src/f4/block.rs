//! The blocks only the STM32F4 has, as a chip description names them.
//!
//! New code of this repository.

use crate::chip::PeriphDesc;
use crate::peripherals::Peripheral;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    Rcc,
    Flash,
    Syscfg,
    /// I2C with CR1/CR2/OAR1/OAR2/DR/SR1/SR2/CCR/TRISE(/FLTR).
    I2c { index: u8, fltr: bool },
    /// SPI with CR1/CR2/SR/DR/CRCPR/RXCRCR/TXCRCR(/I2SCFGR/I2SPR).
    Spi { index: u8 },
    Iwdg,
    Pwr,
    /// DMA controller with eight streams; controller number.
    Dma { index: u8 },
    /// ADC1 with its common registers.
    Adc,
    Crc,
    Wwdg,
    /// Random number generator (deterministic).
    Rng,
}

impl Block {
    /// See [`crate::chip::Model::reset_order`].
    pub fn reset_order(self) -> u8 {
        match self {
            Block::Rcc => 3,
            _ => 1,
        }
    }

    pub(crate) fn build(self, d: &PeriphDesc) -> Box<dyn Peripheral> {
        let irq = |i: usize| d.irqs.get(i).copied().unwrap_or(0xFFFF);
        match self {
            Block::Rcc => Box::new(super::rcc::Rcc::new()),
            Block::Flash => Box::new(super::flash::Flash::new()),
            Block::Syscfg => Box::new(super::exti::Syscfg::new(d.base)),
            Block::I2c { index, .. } => Box::new(super::i2c::I2c::new(index, d.base, irq(0), irq(1))),
            Block::Spi { index } => Box::new(super::spi::Spi::new(index, d.base, irq(0))),
            Block::Iwdg => Box::new(super::misc::Iwdg::new(d.base)),
            Block::Pwr => Box::new(super::misc::Pwr::new(d.base)),
            Block::Dma { index } => Box::new(super::dma::Dma::new(index, d.base, d.irqs)),
            Block::Adc => Box::new(super::adc::Adc::new(d.base, irq(0))),
            Block::Crc => Box::new(super::extra::Crc::new(d.base)),
            Block::Wwdg => Box::new(super::extra::Wwdg::new(d.base, irq(0))),
            Block::Rng => Box::new(super::extra::Rng::new(d.base, irq(0))),
        }
    }
}
