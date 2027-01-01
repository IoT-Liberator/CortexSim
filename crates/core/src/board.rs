//! The board and host interface: what code around a chip uses, so that it
//! does not reach into the chip's models. A device on a bus is handed a
//! [`Context`]; the host that drives the machine also has [`Board`].
//!
//! What is here is for described chips, not for the STM32F103 of
//! [`crate::Mcu`]. The other half of the host's side is on the runner: when it
//! is called ([`crate::mcu::HostFn`]), resets ([`crate::mcu::Mcu::system_reset`])
//! and the observer of exception entry
//! ([`crate::cpu::Cpu::exception_observer`]).
//!
//! New code of this repository.

use crate::soc::{Context, I2cRef, Machine, PinEvent, Soc, SpiRef, UartByte, WaveEvent};
use crate::system::System;

#[cfg(test)]
mod tests;

/// How a family's pins are reached from outside.
pub struct Pins {
    level: fn(&System, u8, u8) -> bool,
    drive: fn(&System, u8, u8, Option<bool>),
}

/// The ports of the ST-lineage parts.
pub(crate) const PORT_PINS: Pins = Pins {
    level: |sys, port, pin| sys.p.st.level(port, pin),
    drive: |sys, port, pin, level| sys.p.st.drive_pin(sys, port, pin, level),
};

impl Pins {
    pub(crate) const fn new(level: fn(&System, u8, u8) -> bool, drive: fn(&System, u8, u8, Option<bool>)) -> Pins {
        Pins { level, drive }
    }
}

impl Context for System {
    fn cycle(&self) -> u64 {
        self.effective_instruction_count()
    }
    fn now_ps(&self) -> u64 {
        self.p.soc.ps(Context::cycle(self))
    }
    fn request_resched(&self) {
        System::request_resched(self)
    }
    fn pin_level(&self, port: u8, pin: u8) -> bool {
        (self.p.policies.pins.level)(self, port, pin)
    }
    fn drive_pin(&self, port: u8, pin: u8, level: Option<bool>) {
        (self.p.policies.pins.drive)(self, port, pin, level)
    }
    fn irq_line(&self, irq: u16, source: u32, level: bool) {
        self.p.soc.irq_level(self, irq, source, level)
    }
}

impl Machine for System {
    fn soc(&self) -> &Soc {
        &self.p.soc
    }
}

/// What the host of a machine does with its board.
pub trait Board: Machine {
    /// Picoseconds of virtual time at `cycle`.
    fn ps(&self, cycle: u64) -> u64 {
        self.soc().ps(cycle)
    }

    /// First cycle at which virtual time reaches `ps`, under the clocks as
    /// they are now.
    fn cycle_at_ps(&self, ps: u128) -> u64 {
        self.soc().clocks.borrow().cycle_at_ps(ps)
    }

    /// The changes of output pins since the last call.
    fn take_pin_events(&self) -> Vec<PinEvent> {
        self.soc().pin_events.borrow_mut().drain(..).collect()
    }

    /// The changes of what timer-capable pins carry since the last call.
    fn take_wave_events(&self) -> Vec<WaveEvent> {
        self.soc().wave_events.borrow_mut().drain(..).collect()
    }

    /// Put a target on I2C controller `bus` (0: the first) at `address`.
    fn attach_i2c(&self, bus: usize, address: u8, device: I2cRef) {
        self.soc().i2c_devs.borrow_mut()[bus].push((address, device));
    }

    /// Put a device on SPI controller `index` (0: the first).
    fn attach_spi(&self, index: usize, device: SpiRef) {
        self.soc().spi_devs.borrow_mut()[index] = Some(device);
    }

    /// Queue `bytes` for the receiver of the ST-lineage USART `index`, whose
    /// registers are at `base`, and start receiving.
    fn uart_send(&self, index: usize, base: u32, bytes: &[u8]) -> Result<(), NoUarts>;

    /// What the ST-lineage USARTs have finished sending since the last call:
    /// (USART index, byte), by USART and then in order.
    fn uart_take_sent(&self) -> Result<Vec<(usize, UartByte)>, NoUarts>;
}

/// The UARTs of this chip are not among those [`Board`] reaches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NoUarts;

impl std::fmt::Display for NoUarts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("the board interface reaches the ST-lineage USARTs only, and this chip's UARTs are not those")
    }
}

impl std::error::Error for NoUarts {}

impl Board for System {
    fn uart_send(&self, index: usize, base: u32, bytes: &[u8]) -> Result<(), NoUarts> {
        if !self.p.policies.board_uarts {
            return Err(NoUarts);
        }
        self.p.st.uart_rx.borrow_mut()[index].extend(bytes);
        self.p.rx_byte(self, base, 0);
        Ok(())
    }

    fn uart_take_sent(&self) -> Result<Vec<(usize, UartByte)>, NoUarts> {
        if !self.p.policies.board_uarts {
            return Err(NoUarts);
        }
        let mut sent = self.p.st.uart_tx.borrow_mut();
        Ok(sent.iter_mut().enumerate().flat_map(|(index, bytes)| bytes.drain(..).map(move |b| (index, b))).collect())
    }
}
