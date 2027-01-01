//! GigaDevice GD32F30x peripheral models, written from the GD32F30x User
//! Manual and the GD32F303xx datasheet (sources per register in
//! docs/chips/GD32F303RC.md). The layout follows the STM32F1 family; the
//! blocks whose register semantics match reuse the event-driven models of
//! [`crate::st`] (USART, TIMER, EXTI) behind a [`Slot`], the others are
//! written here.
//!
//! Every block sits in a [`Slot`], which reports what the register models
//! cannot see themselves: an access while the RCU clock gate is off, and a
//! byte or halfword access to a register that must be accessed by word.
//!
//! New code of this repository.

pub mod adc;
pub mod bkp;
pub mod dma;
mod family;
pub mod fmc;
pub mod gpio;
pub mod i2c;
pub mod misc;
pub mod pmu;
pub mod rcu;
pub mod rtc;
pub mod spi;
pub mod wdg;

#[cfg(test)]
mod tests;

pub(crate) use family::Gd32F30x;

use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;

use crate::chip::{ChipDesc, Model, PeriphDesc};
use crate::soc::dma::Beat;
use crate::st::Block as St;
use crate::peripherals::Peripheral;
use crate::system::System;

/// The blocks that have a model of their own in this module.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    Rcu,
    Fmc,
    Gpio { port: u8 },
    Afio,
    /// I2C `index` (I2C0 is 1: the hub's numbering).
    I2c { index: u8 },
    /// SPI `index` (SPI0 is 1).
    Spi { index: u8 },
    /// DMA controller 0 or 1.
    Dma { index: u8 },
    /// ADC 0 or 1.
    Adc { index: u8 },
    Rtc,
    Bkp,
    Pmu,
    Fwdgt,
    Wwdgt,
    Crc,
    Dbg,
}

impl Block {
    /// See [`Model::reset_order`].
    pub fn reset_order(self) -> u8 {
        match self {
            Block::Gpio { .. } | Block::Afio => 2,
            Block::Rcu => 3,
            _ => 1,
        }
    }
}

/// DMA request lines raised by the models of this module, as bits of
/// `Soc::dma_requests` (the USARTs use `st::dma::Request`, bits 0-9; bit
/// 31 is "a memory-to-memory channel is running").
pub mod req {
    pub const SPI: u8 = 16;
    pub const I2C: u8 = 22;
    pub const ADC0: u8 = 26;
    pub const M2M: u8 = 31;
    /// Receive/transmit request of SPI `index` (1..=3).
    pub fn spi(index: u8, tx: bool) -> u8 {
        SPI + 2 * (index - 1) + u8::from(tx)
    }
    /// Receive/transmit request of I2C `index` (1..=2).
    pub fn i2c(index: u8, tx: bool) -> u8 {
        I2C + 2 * (index - 1) + u8::from(tx)
    }
}

/// State the GD32F30x models share (`sys.p.gd`).
#[derive(Debug)]
pub struct Shared {
    /// RCU enable registers by index (`rcu::AHB`, `APB1`, `APB2`, `ADDAPB1`).
    pub en: [Cell<u32>; 4],
    /// GPIO control registers (CTL0, CTL1) by port.
    pub ctl: RefCell<[[u32; 2]; crate::st::PORTS]>,
    /// AFIO_PCF0 without SWJ_CFG, and the debug-port setting last written.
    pub pcf0: Cell<u32>,
    pub swj: Cell<u32>,
    /// Channels each timer drives (CHxEN and, on TIMER0/7, POEN), by the
    /// hub's timer number.
    pub timer_out: Cell<[u8; 16]>,
    /// CK_ADC in Hz.
    pub adc_hz: Cell<u32>,
    /// IRC40K running.
    pub irc40k: Cell<bool>,
    /// The free watchdog was started (it keeps IRC40K on).
    pub fwdgt_on: Cell<bool>,
    /// DMA controllers with a memory-to-memory channel running.
    pub m2m: [Cell<bool>; 2],
    /// Items left on the DMA channel serving a request line (0: none).
    pub dma_left: Cell<[u32; 32]>,
    /// Completed DMA transfers, counted by (controller, channel, items):
    /// an observation for tests.
    pub dma_transfers: RefCell<BTreeMap<(u8, u8, u32), u64>>,
    /// 12-bit code each analog input converts to (channels 0-17), set by
    /// the board. An input nobody drives reads 0 V.
    pub analog: RefCell<[u16; 18]>,
}

impl Default for Shared {
    fn default() -> Self {
        let mut analog = [0u16; 18];
        // Synthetic internal channels at VREF+ = 3.3 V: the temperature
        // sensor near 25 degC (1.45 V) and V_REFINT (1.2 V).
        analog[16] = 1800;
        analog[17] = 1489;
        Shared {
            en: Default::default(),
            ctl: RefCell::new([gpio::CTL_RESET; crate::st::PORTS]),
            pcf0: Cell::new(0),
            swj: Cell::new(0),
            timer_out: Cell::new([0; 16]),
            // PCLK2 / 2 out of reset.
            adc_hz: Cell::new(rcu::IRC8M_HZ / 2),
            irc40k: Cell::new(false),
            fwdgt_on: Cell::new(false),
            m2m: Default::default(),
            dma_left: Cell::new([0; 32]),
            dma_transfers: Default::default(),
            analog: RefCell::new(analog),
        }
    }
}

/// A DMA request line goes to `level`.
pub(crate) fn dma_line(sys: &System, bit: u8, level: bool) {
    let soc = &sys.p.soc;
    let v = soc.dma_requests.get();
    let n = if level { v | 1 << bit } else { v & !(1 << bit) };
    if n != v {
        soc.dma_requests.set(n);
        if level {
            sys.request_resched();
        }
    }
}

/// Virtual time now, in picoseconds.
pub(crate) fn now_ps(sys: &System) -> u128 {
    sys.p.soc.clocks.borrow().ps(crate::soc::Soc::now(sys))
}
/// First cycle at which virtual time reaches `ps`.
pub(crate) fn cycle_at(sys: &System, ps: u128) -> u64 {
    sys.p.soc.clocks.borrow().cycle_at_ps(ps)
}
pub(crate) const US: u128 = 1_000_000;
pub(crate) const PS: u128 = 1_000_000_000_000;

/// Reused model behind a slot, where the GD32F30x differs from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Extra {
    None,
    /// USART: CTL0 without over-sampling by 8, plus CTL3/RT/STAT1.
    Usart { index: u8 },
    /// TIMER: channels, advanced.
    Timer { index: u8, channels: u8, advanced: bool },
    /// EXTI: SWIEV reads back while the line is pending.
    Exti,
}

/// A peripheral behind its RCU clock gate.
pub struct Slot {
    inner: Box<dyn Peripheral>,
    base: u32,
    gate: Option<(usize, u32)>,
    extra: Extra,
    /// Registers the reused model lacks (USART CTL3 and RT; EXTI SWIEV).
    regs: [u32; 2],
    /// Sub-word accesses the manual allows: (offset, size) -> bool.
    narrow: fn(u32, u8) -> bool,
}

fn word_only(_: u32, _: u8) -> bool {
    false
}
/// Registers of 16 bits (upper half reserved), halfword or word access.
fn half(_: u32, size: u8) -> bool {
    size == 2
}
fn data_at_4(o: u32, _: u8) -> bool {
    o == 0x04
}
fn data_at_c(o: u32, _: u8) -> bool {
    o == 0x0C
}
fn i2c_access(o: u32, size: u8) -> bool {
    size == 2 || o == 0x10
}
fn adc_access(o: u32, size: u8) -> bool {
    size == 2 && o == 0x4C
}
fn crc_access(o: u32, _: u8) -> bool {
    o == 0x04
}

/// Build the model of `block`.
pub fn build(block: Block, d: &PeriphDesc, chip: &'static ChipDesc) -> Box<dyn Peripheral> {
    let irq = |i: usize| d.irqs.get(i).copied().unwrap_or(0xFFFF);
    match block {
        Block::Rcu => Box::new(rcu::Rcu::new(d.base)),
        Block::Fmc => Box::new(fmc::Fmc::new(d.base, irq(0), chip)),
        Block::Gpio { port } => Box::new(gpio::GpioPort::new(port, d.base)),
        Block::Afio => Box::new(gpio::Afio::new(d.base)),
        Block::I2c { index } => Box::new(i2c::I2c::new(index, d.base, irq(0), irq(1))),
        Block::Spi { index } => Box::new(spi::Spi::new(index, d.base, irq(0))),
        Block::Dma { index } => Box::new(dma::Dma::new(index, d.base, d.irqs)),
        Block::Adc { index } => Box::new(adc::Adc::new(index, d.base, irq(0))),
        Block::Rtc => Box::new(rtc::Rtc::new(d.base, irq(0))),
        Block::Bkp => Box::new(bkp::Bkp::new(d.base)),
        Block::Pmu => Box::new(pmu::Pmu::new(d.base)),
        Block::Fwdgt => Box::new(wdg::Fwdgt::new(d.base)),
        Block::Wwdgt => Box::new(wdg::Wwdgt::new(d.base, irq(0))),
        Block::Crc => Box::new(misc::Crc::new(d.base)),
        Block::Dbg => Box::new(misc::Dbg::new(d.base, chip.idcode)),
    }
}

/// Put a model of a GD32F30x chip behind its clock gate.
pub fn adapt(d: &PeriphDesc, chip: &'static ChipDesc, inner: Box<dyn Peripheral>) -> Box<dyn Peripheral> {
    let (extra, narrow): (Extra, fn(u32, u8) -> bool) = match d.model {
        Model::St(St::Usart { index }) => (Extra::Usart { index }, data_at_4),
        Model::St(St::Tim { index, channels, advanced, .. }) => (Extra::Timer { index, channels, advanced }, half),
        Model::St(St::Exti { .. }) => (Extra::Exti, word_only),
        Model::Gd32F30x(b) => (
            Extra::None,
            match b {
                Block::I2c { .. } => i2c_access,
                Block::Spi { .. } => data_at_c,
                Block::Adc { .. } => adc_access,
                Block::Rtc | Block::Bkp | Block::Fwdgt | Block::Wwdgt => half,
                Block::Crc => crc_access,
                _ => word_only,
            },
        ),
        _ => (Extra::None, word_only),
    };
    let gate = chip.gate_of(d.name).map(|g| (g.reg as usize, 1u32 << g.bit));
    Box::new(Slot { inner, base: d.base, gate, extra, regs: [0; 2], narrow })
}

impl Slot {
    /// The clock gate is open; otherwise the access is reported. What the
    /// part answers with the clock off is not in the manual: here reads
    /// give 0 and writes are dropped, and either is a strict error.
    fn clocked(&self, sys: &System, offset: u32, write: bool) -> bool {
        match self.gate {
            Some((r, bit)) if sys.p.gd.en[r].get() & bit == 0 => {
                sys.strict_unmodelled(self.base + offset, write);
                false
            }
            _ => true,
        }
    }

    fn usart_read(&mut self, sys: &System, index: u8, offset: u32) -> u32 {
        match offset {
            // CTL3, RT and STAT1 exist on USART0-2 only.
            0x80 if index <= 3 => self.regs[0],
            0x84 if index <= 3 => self.regs[1],
            // RTF and EBF never come up (their functions are reported);
            // BSY: a frame is being received.
            0x88 if index <= 3 => u32::from(self.inner.is_enabled()) << 16,
            _ => self.inner.read(sys, offset),
        }
    }

    fn usart_write(&mut self, sys: &System, index: u8, offset: u32, v: u32) {
        let report = || sys.strict_unmodelled(self.base + offset, true);
        let uen = self.inner.peek(0x0C).unwrap_or(0) & (1 << 13) != 0;
        match offset {
            // BAUD must not change while the USART is enabled.
            0x08 if uen && self.inner.peek(0x08) != Some(v & 0xFFFF) => report(),
            // CTL0 bits 31:14 are reserved (no over-sampling by 8).
            0x0C => {
                if v & !0x3FFF != 0 {
                    report();
                }
                self.inner.write(sys, offset, v & 0x3FFF);
            }
            0x14 => {
                // UART4 has no DMA request; CTL2 bits 31:11 are reserved.
                if v & !0x7FF != 0 || (index == 5 && v & 0xC0 != 0) {
                    report();
                }
                self.inner.write(sys, offset, v & if index == 5 { 0x73F } else { 0x7FF });
            }
            0x80 | 0x84 if index <= 3 && !uen => {
                // Receiver timeout, block end, smartcard retry, level
                // inversion and MSB first are stored but have no effect.
                if offset == 0x80 && v != 0 {
                    report();
                }
                self.regs[(offset as usize - 0x80) / 4] = if offset == 0x80 { v & 0xF3F } else { v };
            }
            0x80 | 0x84 if index <= 3 => report(),
            // STAT1: clearing RTF/EBF, which are never set.
            0x88 if index <= 3 => {}
            _ => self.inner.write(sys, offset, v),
        }
    }

    /// Offsets a TIMER of this kind has (UM ch. 16).
    fn timer_has(channels: u8, offset: u32) -> bool {
        match offset {
            0x00 | 0x04 | 0x0C..=0x14 | 0x24..=0x2C => true,
            0x50.. => false,
            _ => channels != 0,
        }
    }

    fn timer_write(&mut self, sys: &System, index: u8, channels: u8, advanced: bool, offset: u32, v: u32) {
        // The shared ST timer does more than was checked or wired up for
        // this family (its trigger and DMA signals do not reach here):
        // such settings are reported.
        let unmodelled = match offset {
            // Slave modes other than gating by another timer; ETI.
            0x08 => (v & 7 != 0 && (v & 7 != 5 || v & 0x40 != 0)) || v & 0xFF00 != 0,
            0x0C => v & 0x5F00 != 0,            // DMA requests
            0x14 => v & 0xE0 != 0,              // commutation, trigger, break events
            0x18 | 0x1C => v & 0x0303 != 0,     // input capture
            0x20 => v & 0x0444 != 0,            // complementary outputs
            0x30 => v != 0,                     // repetition
            0x44 => v & (1 << 12) != 0,         // break
            0x48 | 0x4C => true,                // DMA burst
            _ => false,
        };
        if unmodelled {
            sys.strict_unmodelled(self.base + offset, true);
        }
        self.inner.write(sys, offset, v);
        if channels != 0 && matches!(offset, 0x20 | 0x44) {
            if offset == 0x20 {
                self.regs[0] = v;
            } else {
                self.regs[1] = v;
            }
            self.route_timer(sys, index, advanced);
        }
    }

    /// Tell the pins which channels this timer drives.
    fn route_timer(&self, sys: &System, index: u8, advanced: bool) {
        let on = !advanced || self.regs[1] & (1 << 15) != 0;
        let mut out = 0u8;
        for c in 0..4 {
            if on && self.regs[0] & (1 << (4 * c)) != 0 {
                out |= 1 << c;
            }
        }
        let gd = &sys.p.gd;
        let mut t = gd.timer_out.get();
        if t[index as usize] != out {
            t[index as usize] = out;
            gd.timer_out.set(t);
            gpio::change(sys, None, |_| {});
        }
    }
}

impl Peripheral for Slot {
    fn peek(&self, offset: u32) -> Option<u32> {
        self.inner.peek(offset)
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        if !self.clocked(sys, offset, false) {
            return 0;
        }
        match self.extra {
            Extra::Usart { index } => self.usart_read(sys, index, offset),
            Extra::Timer { channels, .. } if !Self::timer_has(channels, offset) => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
            // A software event reads back until the line's PD is cleared.
            Extra::Exti if offset == 0x10 => self.regs[0] & sys.p.st.exti.borrow().pr,
            _ => self.inner.read(sys, offset),
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        if !self.clocked(sys, offset, true) {
            return;
        }
        match self.extra {
            Extra::Usart { index } => self.usart_write(sys, index, offset, v),
            Extra::Timer { index, channels, advanced } => {
                if Self::timer_has(channels, offset) {
                    self.timer_write(sys, index, channels, advanced, offset, v);
                } else {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            Extra::Exti => {
                // Lines 19 and up do not exist outside the CL parts.
                if v & !0x7_FFFF != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if offset == 0x10 {
                    self.regs[0] = (self.regs[0] & sys.p.st.exti.borrow().pr) | v & 0x7_FFFF;
                }
                self.inner.write(sys, offset, v);
                // The RTC alarm needs an event only while line 17 listens.
                sys.request_resched();
            }
            Extra::None => self.inner.write(sys, offset, v),
        }
    }

    fn read_sized(&mut self, sys: &System, offset: u32, size: u8) -> u32 {
        if size < 4 && !(self.narrow)(offset, size) {
            sys.strict_unmodelled(self.base + offset, false);
        }
        self.read(sys, offset)
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if size < 4 && !(self.narrow)(offset, size) {
            sys.strict_unmodelled(self.base + offset, true);
        }
        self.write(sys, offset, v)
    }

    fn rx_byte(&mut self, sys: &System, byte: u8) {
        self.inner.rx_byte(sys, byte)
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.inner.next_event(sys)
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.inner.service(sys, now)
    }
    fn reset_model(&mut self, sys: &System) {
        self.regs = [0; 2];
        self.inner.reset_model(sys);
        if let Extra::Timer { index, advanced, .. } = self.extra {
            self.route_timer(sys, index, advanced);
        }
    }
    fn system_reset(&mut self, sys: &System) {
        self.regs = [0; 2];
        self.inner.system_reset(sys);
        if let Extra::Timer { index, advanced, .. } = self.extra {
            self.route_timer(sys, index, advanced);
        }
    }
    fn dma_next(&mut self, requests: u32) -> Option<Beat> {
        self.inner.dma_next(requests)
    }
    fn dma_done(&mut self, sys: &System, stream: usize) {
        self.inner.dma_done(sys, stream)
    }
    fn flash_store(&mut self, sys: &System, addr: u32, size: u32, v: u32, cells: &[Cell<u8>]) {
        self.inner.flash_store(sys, addr, size, v, cells)
    }
    fn pwm_duty(&self, channel: u32) -> Option<u32> {
        self.inner.pwm_duty(channel)
    }
    /// Work in progress that stops when the clock gate closes.
    fn is_enabled(&self) -> bool {
        match self.extra {
            Extra::Timer { .. } => self.inner.peek(0).unwrap_or(0) & 1 != 0,
            _ => self.inner.is_enabled(),
        }
    }
}
