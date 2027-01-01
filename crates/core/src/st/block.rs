//! The blocks of the register models several families use, as a chip
//! description names them.
//!
//! New code of this repository.

use crate::chip::PeriphDesc;
use crate::peripherals::Peripheral;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// GPIO with MODER/OTYPER/OSPEEDR/PUPDR/IDR/ODR/BSRR/LCKR/AFR; port index.
    Gpio { port: u8 },
    Exti { lines: u8 },
    /// USART with SR/DR/BRR/CR1-3/GTPR (STM32F1/F2/F4 layout).
    Usart { index: u8 },
    /// General-purpose or advanced timer; counter width in bits, channels.
    Tim { index: u8, bits: u8, channels: u8, advanced: bool },
    /// RTC with calendar, alarms, wake-up timer and backup registers.
    Rtc,
    Dbgmcu,
}

impl Block {
    /// See [`crate::chip::Model::reset_order`].
    pub fn reset_order(self) -> u8 {
        match self {
            Block::Tim { .. } => 0,
            Block::Gpio { .. } => 2,
            _ => 1,
        }
    }

    /// `run_at_zero`: see [`crate::family::Policies::timers_run_with_zero_reload`].
    pub(crate) fn build(self, d: &PeriphDesc, idcode: u32, run_at_zero: bool) -> Box<dyn Peripheral> {
        let irq = |i: usize| d.irqs.get(i).copied().unwrap_or(0xFFFF);
        match self {
            Block::Gpio { port } => Box::new(super::gpio::GpioPort::new(port, d.base)),
            Block::Exti { lines } => Box::new(super::exti::Exti::new(d.base, lines)),
            Block::Usart { index } => Box::new(super::usart::Usart::new(index, d.base, irq(0))),
            Block::Tim { index, bits, channels, advanced } => {
                let up = irq(0);
                let cc = if d.irqs.len() > 1 { irq(1) } else { up };
                let mut t = super::tim::Tim::new(index, d.base, bits == 32, channels, advanced, up, cc);
                // Advanced timers: break, then trigger and commutation.
                t.set_break_irqs(irq(2), irq(3));
                t.run_at_zero(run_at_zero);
                Box::new(t)
            }
            Block::Rtc => Box::new(super::rtc::Rtc::new(d.base, irq(0), irq(1))),
            Block::Dbgmcu => Box::new(super::dbgmcu::Dbgmcu::new(d.base, idcode)),
        }
    }
}
