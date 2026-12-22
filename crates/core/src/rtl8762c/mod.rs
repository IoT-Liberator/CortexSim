//! Realtek RTL8762C: the Synopsys DesignWare blocks of the chip (GPIO,
//! basic timers, I2C, SPI, GDMA), its image format and a stand-in for its
//! mask ROM; of the Realtek-specific part UART0 and the clock gates. The
//! rest (pin multiplexer, power control, RTC, ADC, PWM, watchdog, flash
//! controller, radio) has no model: an access there stops with the address.
//!
//! What a fact rests on is marked VENDOR-PUBLIC, PUBLIC, SIBLING or UNKNOWN
//! as explained in `chip/rtl8762c.rs`. "DW" marks behaviour of the
//! DesignWare block itself as open drivers use it (Zephyr `gpio_dw`,
//! `i2c_dw`, `spi_dw`, `dma_dw`, `counter_dw_timer`; Linux `gpio-dwapb`,
//! `dw_apb_timer`, `i2c-designware`, `dw_dmac`; Renode's MIT models). That
//! the chip contains these blocks is SIBLING.
//!
//! **Clock gates are remembered but only UART0 obeys its own** (see
//! `sysctl`): firmware that forgets another one runs here and would fail on
//! the part.
//!
//! New code of this repository.

pub mod app;
pub mod gdma;
pub mod gpio;
pub mod i2c;
pub mod image;
pub mod os;
pub mod report;
pub mod rom;
pub mod spi;
pub mod sysctl;
pub mod timer;
pub mod uart;

#[cfg(test)]
mod tests;

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use crate::chip::{ChipDesc, Family, PeriphDesc, RegionKind};
use crate::peripherals::Peripheral;
use crate::system::System;

/// "The interrupt line of this source is UNKNOWN."
pub const NO_IRQ: u16 = 0xFFFF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Gpio,
    Timers,
    I2c { index: u8 },
    Spi { index: u8 },
    Gdma,
    Uart,
    Gates,
    Settings,
    SeedWord,
}

/// What each external interrupt line serves. VENDOR-PUBLIC (SDK User Guide
/// v1.1, 7.2).
pub const IRQ_SOURCES: [&str; 32] = [
    "system", "watchdog", "Bluetooth MAC", "timer 3", "timer 2", "platform", "I2S0 transmit", "I2S0 receive",
    "timers 4 to 7", "GPIO 4", "GPIO 5", "UART1", "UART0", "RTC", "SPI0", "SPI1",
    "I2C0", "I2C1", "ADC", "secondary peripherals", "GDMA channel 0", "GDMA channel 1", "GDMA channel 2", "GDMA channel 3",
    "GDMA channel 4", "GDMA channel 5", "GPIO group 3", "GPIO group 2", "infrared", "GPIO group 1", "GPIO group 0", "UART2",
];

/// What shares line 19. VENDOR-PUBLIC (same section). Where software reads
/// which of them raised it is UNKNOWN (question D2).
pub const IRQ19_SOURCES: [&str; 9] = [
    "SPI flash controller", "quadrature decoder", "key scan", "2-wire SPI", "analog comparator",
    "mailbox", "I2S1 transmit", "I2S1 receive", "LCD",
];

/// A DMA request of a modelled block. Which handshake number the chip gives
/// it is UNKNOWN (question F7): see [`Shared::handshakes`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Req {
    Spi0Tx,
    Spi0Rx,
    Spi1Tx,
    Spi1Rx,
    I2c0Tx,
    I2c0Rx,
    I2c1Tx,
    I2c1Rx,
    Uart0Rx,
}

impl Req {
    pub(crate) fn burst(self) -> u32 {
        1 << self as u8
    }
    /// At least one item is there, although fewer than a burst.
    pub(crate) fn single(self) -> u32 {
        0x1_0000 << self as u8
    }
    /// The request that goes with a data register, by direction.
    fn of_register(addr: u32, from_peripheral: bool) -> Option<Req> {
        let uart = crate::chip::RTL8762CMF.find("UART0")?.base;
        (from_peripheral && addr == uart + 0x24).then_some(Req::Uart0Rx)
    }
}

/// State outside the bus borrow.
#[derive(Default)]
pub struct Shared {
    /// The chip is of this family.
    pub on: bool,
    rom: Option<(u32, u32)>,
    /// The core is about to fetch from the missing ROM.
    pub(crate) rom_entry: Cell<Option<u32>>,
    pub gpio: RefCell<gpio::State>,
    /// FIFO entries of SPI0/1 and I2C0/1. UNKNOWN (F5, F6), so None: then
    /// whatever holds for every depth of two or more works, and what
    /// depends on the depth is reported.
    pub spi_fifo: Cell<Option<u8>>,
    pub i2c_fifo: Cell<Option<u8>>,
    /// GDMA handshake numbers. UNKNOWN, so empty: a transfer with a
    /// peripheral is refused until the emulator's user fills this in.
    pub handshakes: Rc<RefCell<Vec<(u8, Req)>>>,
    /// Take a handshake number missing above from the first transfer that
    /// uses it, by the data register that transfer names. A wrong number in
    /// the firmware then goes unnoticed.
    pub learn_handshakes: Rc<Cell<bool>>,
    /// UART0's wire.
    pub uart: RefCell<uart::Line>,
    /// Input clock of UART0. UNKNOWN (E3); 40 MHz fits (see `uart`).
    pub uart_hz: Cell<u32>,
    uart0_on: Cell<bool>,
    pub seed_word: Cell<u32>,
    /// Asserted requests: bit `Req` for a burst, bit 16 + `Req` for a single.
    pub(crate) req: Rc<Cell<u32>>,
}

/// In `F4Hub::dma_requests`: a request of this family is up.
const REQ_FLAG: u32 = 1 << 29;

impl Shared {
    pub fn new(chip: Option<&ChipDesc>) -> Self {
        let Some(c) = chip.filter(|c| c.family == Family::Rtl8762c) else { return Self::default() };
        let rom = c.regions().iter().find(|r| r.kind == RegionKind::MissingRom).map(|r| (r.base, r.size));
        Shared { on: true, rom, uart_hz: Cell::new(c.reset_clocks.hclk), ..Self::default() }
    }

    pub(crate) fn uart0_clocked(&self) -> bool {
        self.uart0_on.get()
    }

    pub fn in_rom(&self, addr: u32) -> bool {
        self.rom.is_some_and(|(b, n)| addr.wrapping_sub(b) < n)
    }

    /// Called where a fetch found no mapped memory.
    #[cold]
    pub(crate) fn enters_rom(&self, pc: u32) -> bool {
        let yes = self.in_rom(pc);
        if yes {
            self.rom_entry.set(Some(pc));
        }
        yes
    }

    pub(crate) fn request(&self, sys: &System, r: Req, burst: bool, single: bool) {
        let v = self.req.get() & !(r.burst() | r.single());
        let n = v | if burst { r.burst() } else { 0 } | if single { r.single() } else { 0 };
        if n != self.req.replace(n) {
            let f = &sys.p.f4.dma_requests;
            f.set(if n != 0 { f.get() | REQ_FLAG } else { f.get() & !REQ_FLAG });
            sys.request_resched();
        }
    }
}

/// Accesses outside the peripheral bus proper that the generic core model
/// would answer with something this chip is not known to have.
pub(crate) fn core_refuses(sys: &System, addr: u32, write: Option<u32>) -> bool {
    let refuse = match addr {
        // Peripheral bit-band alias: an option of the core, UNKNOWN (B8).
        0x4200_0000..=0x43FF_FFFF => true,
        // The STM32 debug ID register of the generic model.
        0xE004_2000..=0xE004_2003 => true,
        // SysTick calibration value: UNKNOWN.
        0xE000_E01C..=0xE000_E01F => true,
        // SysTick on the external reference: its rate, and whether it
        // exists, is UNKNOWN (E5; 32 kHz is SIBLING only).
        0xE000_E010 => write.is_some_and(|v| v & 5 == 1),
        // SLEEPDEEP: what the chip's low-power modes do is UNKNOWN (E6).
        0xE000_ED10 => write.is_some_and(|v| v & 4 != 0),
        _ => false,
    };
    if refuse {
        sys.strict_unmodelled(addr, write.is_some());
    }
    refuse
}

/// The registers are 32 bits wide; what the bus does with a narrower write
/// is not documented, except that data registers take one. True: refused.
fn narrow(sys: &System, addr: u32, size: u8, data_register: bool) -> bool {
    let bad = size != 4 && !(data_register && addr & 3 == 0);
    if bad {
        sys.strict_unmodelled(addr, true);
    }
    bad
}

pub(crate) fn build(k: Kind, d: &PeriphDesc, s: &Shared) -> Box<dyn Peripheral> {
    let (b, irq) = (d.base, d.irqs.first().copied().unwrap_or(NO_IRQ));
    match k {
        Kind::Gpio => Box::new(gpio::Gpio::new(b)),
        Kind::Timers => Box::new(timer::Timers::new(b, d.irqs)),
        Kind::I2c { index } => Box::new(i2c::I2c::new(index, b, irq)),
        Kind::Spi { index } => Box::new(spi::Spi::new(index, b, irq)),
        Kind::Gdma => Box::new(gdma::Gdma::new(b, d.irqs, s.handshakes.clone(), s.learn_handshakes.clone(), s.req.clone())),
        Kind::Uart => Box::new(uart::Uart::new(b, irq)),
        Kind::Gates => Box::new(sysctl::Remembered::gates(b)),
        Kind::Settings => Box::new(sysctl::Remembered::settings(b)),
        Kind::SeedWord => Box::new(sysctl::SeedWord { base: b }),
    }
}
