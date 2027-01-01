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

use crate::soc::{Context, I2cRef, Machine, Mmio, PinEvent, Soc, SpiRef, UartByte, WaveEvent};
use crate::system::System;

pub use crate::chip::part;
pub use crate::mcu::{Mcu, Stop};

#[cfg(all(test, feature = "stm32f4", feature = "rtl8762c"))]
mod tests;

/// How a family's pins are reached from outside.
pub struct Pins {
    level: fn(&System, u8, u8) -> bool,
    drive: fn(&System, u8, u8, Option<bool>),
}

/// The ports of the ST-lineage parts.
#[cfg(feature = "st")]
pub(crate) const PORT_PINS: Pins = Pins {
    level: |sys, port, pin| sys.p.st_pin_level(port, pin),
    drive: |sys, port, pin, level| sys.p.st_drive_pin(sys, port, pin, level),
};

impl Pins {
    /// No pins: they read low and ignore driving.
    pub(crate) const INERT: Pins = Pins::new(|_, _, _| false, |_, _, _, _| {});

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

    /// Put `model` at `size` bytes from `base`, in the peripheral space and
    /// where the chip has no model. A described chip only; to be called
    /// while the machine is not running.
    fn map(&self, base: u32, size: u32, model: Box<dyn Mmio>) -> Result<(), MapError>;

    /// Queue `bytes` for the receiver of the ST-lineage USART `index`, whose
    /// registers are at `base`, and start receiving.
    fn uart_send(&self, index: usize, base: u32, bytes: &[u8]) -> Result<(), NoUarts>;

    /// What the ST-lineage USARTs have finished sending since the last call:
    /// (USART index, byte), by USART and then in order.
    fn uart_take_sent(&self) -> Result<Vec<(usize, UartByte)>, NoUarts>;
}

/// The peripheral space a model can be mapped into, without the bit-band
/// alias.
const MAPPABLE: [(u32, u32); 4] =
    [(0x4000_0000, 0x4200_0000), (0x4400_0000, 0x5100_0000), (0x6000_0000, 0x6200_0000), (0xA000_0000, 0xA200_0000)];

/// Why [`Board::map`] did not place a model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapError {
    /// The range is empty or not in the peripheral space.
    Outside,
    /// A model is there already.
    Taken,
    /// The machine has no chip description.
    NoChip,
}

impl std::fmt::Display for MapError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            MapError::Outside => "the range is not in the peripheral space",
            MapError::Taken => "a model is mapped there already",
            MapError::NoChip => "only a described chip takes models from outside",
        })
    }
}

impl std::error::Error for MapError {}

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
    fn map(&self, base: u32, size: u32, model: Box<dyn Mmio>) -> Result<(), MapError> {
        if self.p.chip.is_none() {
            return Err(MapError::NoChip);
        }
        let end = base.checked_add(size).filter(|_| size != 0).ok_or(MapError::Outside)?;
        if !MAPPABLE.iter().any(|&(from, to)| from <= base && end <= to) {
            return Err(MapError::Outside);
        }
        let mut bus = self.p.bus.borrow_mut();
        if bus.iter().any(|s| s.start < end && base < s.end) {
            return Err(MapError::Taken);
        }
        bus.register(base, end, false, Box::new(model));
        self.p.mapped.borrow_mut().push(base);
        // The slots have moved.
        self.p.soc.scheduled.borrow_mut().clear();
        Ok(())
    }

    fn uart_send(&self, index: usize, base: u32, bytes: &[u8]) -> Result<(), NoUarts> {
        if !self.p.policies.board_uarts {
            return Err(NoUarts);
        }
        self.p.queue_uart_rx(index, bytes);
        self.p.rx_byte(self, base, 0);
        Ok(())
    }

    fn uart_take_sent(&self) -> Result<Vec<(usize, UartByte)>, NoUarts> {
        if !self.p.policies.board_uarts {
            return Err(NoUarts);
        }
        Ok(self.p.take_uart_tx())
    }
}

#[cfg(test)]
mod plain_tests {
    use crate::soc::Context;
    use crate::system::System;

    /// The same whichever families the build has.
    #[test]
    fn pins_of_a_bus_without_a_chip_description_are_inert() {
        let sys = System::new();
        for pin in [0, 5, 15] {
            sys.drive_pin(0, pin, Some(true));
            assert!(!sys.pin_level(0, pin), "{pin}");
        }
    }
}
