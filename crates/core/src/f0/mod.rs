//! STM32F0 peripheral models (RM0360 for the STM32F030), event driven and
//! strict like the F4 ones: a register, bit or mode that is not modelled
//! is reported, never a silent zero.
//!
//! State the models share with each other, the core and the board lives in
//! [`F0Hub`]. Time is kept in picoseconds of virtual time where a kernel
//! clock other than the bus clock may drive a peripheral, and converted to
//! core cycles only for scheduling.
//!
//! Every model sits behind [`Gated`], which applies what the bus does: a
//! peripheral without its RCC clock reads 0 and drops writes (reported),
//! and byte or halfword accesses follow the bridge in front of it.

pub mod adc;
pub mod dma;
pub mod exti;
pub mod flash;
pub mod gpio;
pub mod i2c;
pub mod misc;
pub mod rcc;
pub mod spi;
pub mod tim;
pub mod usart;

#[cfg(test)]
pub(crate) mod testkit;

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use crate::chip::{ChipDesc, PeriphDesc};
use crate::st::{Clocks, Hooks};
use crate::peripherals::Peripheral;
use crate::system::System;

pub const PS: u128 = 1_000_000_000_000;
/// LSI nominal frequency (DS9773 LSI oscillator table, typical).
pub const LSI_HZ: u32 = 40_000;

/// The peripherals of this family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Rcc,
    Flash,
    Gpio { port: u8 },
    Syscfg,
    Exti,
    Usart { index: u8 },
    I2c { index: u8 },
    Spi { index: u8 },
    Tim { index: u8 },
    Adc,
    Dma,
    Iwdg,
    Wwdg,
    Rtc,
    Pwr,
    Crc,
    Dbgmcu,
}

impl Kind {
    pub fn reset_order(&self) -> u8 {
        match self {
            Kind::Tim { .. } => 0,
            Kind::Gpio { .. } => 2,
            Kind::Rcc => 3,
            _ => 1,
        }
    }
    fn access(&self) -> Access {
        match self {
            Kind::Flash | Kind::Dma | Kind::Exti => Access::Word,
            Kind::Rcc => Access::Lanes,
            Kind::Gpio { .. } | Kind::Spi { .. } | Kind::Crc => Access::Native,
            _ => Access::Apb,
        }
    }
}

/// What a byte or halfword access does.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Access {
    /// Word access only (RM0360 §3.5, §10.6, §11.3): reported and dropped.
    Word,
    /// The APB bridge repeats the narrow data over the word (RM0360 §2.1).
    Apb,
    /// Only the addressed byte lanes change.
    Lanes,
    /// The model handles access sizes itself.
    Native,
}

/// DMA request sources (RM0360 table 26).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Req {
    Adc,
    Spi1Rx,
    Spi1Tx,
    Spi2Rx,
    Spi2Tx,
    Usart1Tx,
    Usart1Rx,
    Usart2Tx,
    Usart2Rx,
    I2c1Tx,
    I2c1Rx,
    I2c2Tx,
    I2c2Rx,
    /// From here on requests are events of a timer: latched until served.
    Tim1Ch1,
    Tim1Ch2,
    Tim1Ch3,
    Tim1Ch4,
    Tim1Up,
    Tim1Trig,
    Tim1Com,
    Tim3Ch1,
    Tim3Ch3,
    Tim3Ch4,
    Tim3Up,
    Tim3Trig,
    Tim6Up,
    Tim15Ch1,
    Tim15Up,
    Tim15Trig,
    Tim15Com,
    Tim16Ch1,
    Tim16Up,
    Tim17Ch1,
    Tim17Up,
}

/// An edge on a pin routed to a timer input.
#[derive(Clone, Copy, Debug)]
pub struct Edge {
    pub timer: u8,
    /// Channel 0-3, or [`BKIN`].
    pub channel: u8,
    pub level: bool,
    pub cycle: u64,
}

/// `TimPin::channel` of a complementary output is 4 + channel.
pub const CHN: u8 = 4;
/// `TimPin::channel` of a break input.
pub const BKIN: u8 = 7;

/// The shared pins and EXTI lines as the F0 hears them.
pub(crate) const HOOKS: Hooks = Hooks {
    pin_edge: |sys, port, pin, level| sys.p.f0.pin_edge(sys, port, pin, level),
    event: |sys| sys.p.f0.event.set(true),
};

/// F0 state outside the bus borrow.
pub struct F0Hub {
    /// The chip is of this family.
    pub on: bool,
    /// Per-machine assumptions about reserved timer word probes.
    pub timer_bus: tim::TimerBus,
    /// SYSCFG_CFGR1.MEM_MODE: what address 0 shows.
    pub mem_mode: Cell<u8>,
    /// Cycle until which the flash stalls accesses.
    pub flash_busy_until: Cell<u64>,
    /// FLASH_ACR.LATENCY.
    pub latency: Cell<u32>,
    /// The access in progress ends in a bus error (HardFault).
    pub bus_error: Cell<bool>,
    /// An EXTI event line pulsed (wakes WFE).
    pub event: Cell<bool>,
    /// Option bytes at 0x1FFF_F800 (value, complement pairs).
    pub options: Cell<Option<[u8; 12]>>,
    /// RCC enable registers: AHB, APB2, APB1.
    pub enr: Cell<[u32; 3]>,
    /// SYSCFG_CFGR1 (DMA remap bits), shared with the DMA model.
    pub cfgr1: Rc<Cell<u32>>,
    /// Asserted DMA requests, a bit per [`Req`].
    pub req: Rc<Cell<u64>>,
    /// Transfers a latched timer request still asks for.
    beats: RefCell<[u32; 40]>,
    pub edges: RefCell<Vec<Edge>>,
    /// 12-bit code each ADC input converts to (0-15 pins, 16 temperature
    /// sensor, 17 VREFINT); the board sets them.
    pub adc_in: RefCell<[u16; 18]>,
    /// ADC external triggers: (cycle, EXTSEL).
    pub adc_trig: RefCell<Vec<(u64, u8)>>,
    /// EXTSEL + 1 while the ADC waits for that trigger.
    pub adc_ext: Cell<u8>,
    /// Falling RCC edges during an active TX or RX frame, counted once
    /// per edge for USART1 and USART2 respectively. Board diagnostics
    /// survive peripheral reset, like the host UART transcript.
    pub usart_interruptions: [Cell<u64>; 2],
    /// Cycle of the first mid-frame stop for each USART. A board can
    /// distinguish a complete earlier reply in the same service interval.
    pub first_usart_interruption: [Cell<Option<u64>>; 2],
    /// Kernel clocks picked in RCC_CFGR3 (0: not running).
    pub usart1_hz: Cell<u32>,
    pub i2c1_hz: Cell<u32>,
    /// HSI14 usable by the ADC.
    pub hsi14: Cell<bool>,
    /// CR2.HSI14DIS clear: the ADC may start HSI14 itself.
    pub hsi14_auto: Cell<bool>,
}

impl F0Hub {
    pub fn new(chip: Option<&ChipDesc>) -> Self {
        let on = chip.is_some_and(|c| c.family == crate::chip::Family::Stm32F0);
        F0Hub {
            on,
            timer_bus: tim::TimerBus::default(),
            mem_mode: Cell::new(0),
            flash_busy_until: Cell::new(0),
            latency: Cell::new(0),
            bus_error: Cell::new(false),
            event: Cell::new(false),
            options: Cell::new(on.then_some(flash::OPTIONS_FACTORY)),
            enr: Cell::new(rcc::ENR_RESET),
            cfgr1: Rc::default(),
            req: Rc::default(),
            beats: RefCell::new([0; 40]),
            edges: RefCell::default(),
            adc_in: RefCell::new([0; 18]),
            adc_trig: RefCell::default(),
            adc_ext: Cell::new(0),
            usart_interruptions: Default::default(),
            first_usart_interruption: Default::default(),
            usart1_hz: Cell::new(rcc::HSI_HZ),
            i2c1_hz: Cell::new(rcc::HSI_HZ),
            hsi14: Cell::new(false),
            hsi14_auto: Cell::new(true),
        }
    }

    /// Option byte area read (None: `a` is outside it).
    pub fn option_read(&self, a: u32, size: u8) -> Option<u32> {
        let o = a.wrapping_sub(flash::OPTIONS_BASE) as usize;
        let b = self.options.get()?;
        (o < b.len()).then(|| (0..size as usize).fold(0, |v, i| v | u32::from(b[o + i]) << (8 * i)))
    }

    /// Request line `r` goes to `level` (peripherals with level requests).
    pub fn dma_level(&self, sys: &System, r: Req, level: bool) {
        let bit = 1u64 << r as u8;
        let v = self.req.get();
        let n = if level { v | bit } else { v & !bit };
        if n != v {
            self.req.set(n);
            self.sync_flag(sys);
            if level {
                sys.request_resched();
            }
        }
    }

    /// A timer event asks for `beats` transfers.
    pub fn dma_event(&self, sys: &System, r: Req, beats: u32) {
        self.beats.borrow_mut()[r as usize] = beats;
        self.dma_level(sys, r, true);
    }

    /// The DMA served request `bit` once.
    fn dma_served(&self, sys: &System, bit: u8) {
        if bit < Req::Tim1Ch1 as u8 {
            return; // the peripheral drops its line itself
        }
        let left = {
            let mut b = self.beats.borrow_mut();
            b[bit as usize] = b[bit as usize].saturating_sub(1);
            b[bit as usize]
        };
        if left == 0 {
            self.req.set(self.req.get() & !(1 << bit));
            self.sync_flag(sys);
        }
    }

    /// Tell the runner whether the DMA has anything to look at.
    fn sync_flag(&self, sys: &System) {
        let f = &sys.p.soc.dma_requests;
        f.set(if self.req.get() != 0 { f.get() | 1 << 30 } else { f.get() & !(1 << 30) });
    }

    /// A pin changed its level: tell the timer whose input it is.
    pub fn pin_edge(&self, sys: &System, port: u8, pin: u8, level: bool) {
        if let Some((timer, channel)) = sys.p.st.pin_timer(port, pin) {
            if channel < CHN || channel == BKIN {
                self.edges.borrow_mut().push(Edge { timer, channel, level, cycle: crate::soc::Soc::now(sys) });
                sys.request_resched();
            }
        }
    }
}

/// Virtual time now, in ps.
pub fn now_ps(sys: &System) -> u128 {
    ps_at(sys, crate::soc::Soc::now(sys))
}
pub fn ps_at(sys: &System, cycle: u64) -> u128 {
    sys.p.soc.clocks.borrow().ps(cycle)
}
pub fn cycle_of(sys: &System, ps: u128) -> u64 {
    sys.p.soc.clocks.borrow().cycle_at_ps(ps)
}
pub fn clocks(sys: &System) -> Clocks {
    Clocks::from(sys.p.soc.clocks.borrow().current())
}
pub fn min_event(a: Option<u64>, b: Option<u64>) -> Option<u64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (x, y) => x.or(y),
    }
}

/// Build the model of a table entry.
pub fn build(k: Kind, d: &PeriphDesc, chip: &ChipDesc) -> Box<dyn Peripheral> {
    let irq = d.irqs.first().copied().unwrap_or(0xFFFF);
    let b = d.base;
    let inner: Box<dyn Peripheral> = match k {
        Kind::Rcc => Box::new(rcc::Rcc::new(b, irq)),
        Kind::Flash => Box::new(flash::Flash::new(b, irq, chip.flash_base, chip.flash_size)),
        Kind::Gpio { port } => Box::new(gpio::Gpio::new(port, b)),
        Kind::Syscfg => Box::new(exti::Syscfg::new(b)),
        Kind::Exti => Box::new(exti::Exti::new(b)),
        Kind::Usart { index } => Box::new(usart::Usart::new(index, b, irq)),
        Kind::I2c { index } => Box::new(i2c::I2c::new(index, b, irq)),
        Kind::Spi { index } => Box::new(spi::Spi::new(index, b, irq)),
        Kind::Tim { index } => Box::new(tim::Tim::new(index, b, d.irqs)),
        Kind::Adc => Box::new(adc::Adc::new(b, irq)),
        Kind::Dma => Box::new(dma::Dma::new(b, d.irqs, chip)),
        Kind::Iwdg => Box::new(misc::Iwdg::new(b)),
        Kind::Wwdg => Box::new(misc::Wwdg::new(b, irq)),
        Kind::Rtc => Box::new(misc::Rtc::new(b, irq)),
        Kind::Pwr => Box::new(misc::Pwr::new(b)),
        Kind::Crc => Box::new(misc::Crc::new(b)),
        Kind::Dbgmcu => Box::new(misc::Dbgmcu::new(b, chip.idcode)),
    };
    let gate = chip.gate_of(d.name).map(|g| (g.reg as usize, 1u32 << g.bit));
    Box::new(Gated { inner, base: b, gate, access: k.access(), timer: matches!(k, Kind::Tim { .. }) })
}

/// A peripheral behind its clock gate and bus bridge.
struct Gated {
    inner: Box<dyn Peripheral>,
    base: u32,
    gate: Option<(usize, u32)>,
    access: Access,
    timer: bool,
}

impl Gated {
    fn enabled(&self, sys: &System) -> bool {
        self.gate.map_or(true, |(r, bit)| sys.p.f0.enr.get()[r] & bit != 0)
    }
    fn clocked(&self, sys: &System, offset: u32, write: bool) -> bool {
        let on = self.enabled(sys);
        if !on {
            sys.strict_unmodelled(self.base + offset, write);
        }
        on
    }
}

impl Peripheral for Gated {
    fn peek(&self, offset: u32) -> Option<u32> {
        self.inner.peek(offset)
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        if !self.clocked(sys, offset, false) {
            return 0;
        }
        // Only aligned word transactions reach this path. Never extend an
        // assumption about a reserved word to byte or halfword accesses.
        if self.timer {
            if let Some(value) = sys.p.f0.timer_bus.read(self.base + offset) {
                return value;
            }
        }
        self.inner.read(sys, offset)
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        if !self.clocked(sys, offset, true) {
            return;
        }
        if self.timer && sys.p.f0.timer_bus.write(self.base + offset, v) {
            return;
        }
        self.inner.write(sys, offset, v)
    }
    fn read_sized(&mut self, sys: &System, offset: u32, size: u8) -> u32 {
        if !self.clocked(sys, offset, false) {
            return 0;
        }
        if size != 4 && self.access == Access::Word {
            sys.strict_unmodelled(self.base + offset, false);
        }
        self.inner.read_sized(sys, offset, size)
    }
    /// `offset` keeps its byte lane (see `Peripherals::write`).
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !self.clocked(sys, offset, true) {
            return;
        }
        let word = offset & !3;
        let v = if size == 1 { v & 0xFF } else if size == 2 { v & 0xFFFF } else { v };
        match self.access {
            _ if size == 4 => self.inner.write(sys, offset, v),
            Access::Native => self.inner.write_sized(sys, offset, size, v),
            Access::Word => sys.strict_unmodelled(self.base + offset, true),
            Access::Apb => {
                let v = if size == 1 { v * 0x0101_0101 } else { v * 0x0001_0001 };
                self.inner.write(sys, word, v)
            }
            Access::Lanes => {
                let shift = 8 * (offset & 3);
                let lane = if size == 1 { 0xFFu32 } else { 0xFFFF } << shift;
                let old = self.inner.read(sys, word);
                self.inner.write(sys, word, old & !lane | v << shift & lane)
            }
        }
    }
    // An external master addressing a stopped peripheral gets no ACK.
    // This is bus traffic, not a CPU access to a clock-gated register.
    fn i2c_slave_start(&mut self, sys: &System, addr: u16, read: bool) -> bool {
        self.enabled(sys) && self.inner.i2c_slave_start(sys, addr, read)
    }
    fn i2c_slave_write(&mut self, sys: &System, byte: u8) -> bool {
        self.enabled(sys) && self.inner.i2c_slave_write(sys, byte)
    }
    fn i2c_slave_read(&mut self, sys: &System) -> Option<u8> {
        if self.enabled(sys) { self.inner.i2c_slave_read(sys) } else { None }
    }
    fn i2c_slave_stop(&mut self, sys: &System) -> bool {
        self.enabled(sys) && self.inner.i2c_slave_stop(sys)
    }
    fn rx_byte(&mut self, sys: &System, byte: u8) {
        self.inner.rx_byte(sys, byte)
    }
    fn clock_gate(&mut self, sys: &System, enabled: bool) -> bool {
        self.inner.clock_gate(sys, enabled)
    }
    fn is_enabled(&self) -> bool {
        self.inner.is_enabled()
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.inner.next_event(sys)
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.inner.service(sys, now)
    }
    fn reset_model(&mut self, sys: &System) {
        self.inner.reset_model(sys)
    }
    fn system_reset(&mut self, sys: &System) {
        self.inner.system_reset(sys)
    }
    fn dma_next(&mut self, requests: u32) -> Option<crate::soc::dma::Beat> {
        self.inner.dma_next(requests)
    }
    fn dma_done(&mut self, sys: &System, stream: usize) {
        self.inner.dma_done(sys, stream)
    }
    fn flash_store(&mut self, sys: &System, addr: u32, size: u32, v: u32, cells: &[Cell<u8>]) {
        self.inner.flash_store(sys, addr, size, v, cells)
    }
}

#[cfg(test)]
mod tests {
    use super::testkit::*;
    use crate::chip::STM32F030C8;

    #[test]
    fn a_peripheral_without_its_clock_reads_zero_and_is_reported() {
        // The flash interface clock is on after reset; the RCC, EXTI, RTC
        // and IWDG have no enable bit.
        for d in STM32F030C8.periphs {
            let gated = STM32F030C8.gates.iter().any(|g| g.name == d.name) && d.name != "FLASH";
            let m = chip();
            let off = if d.name == "SPI1" || d.name == "SPI2" { 4 } else { 0 };
            w(&m, d.base + off, 1);
            assert_eq!(!errors(&m).is_empty(), gated, "{}", d.name);
            if gated {
                assert_eq!(r(&m, d.base + off), 0, "{}", d.name);
            }
        }
    }
}
