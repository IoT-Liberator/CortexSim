//! STM32F4-family peripheral models (RM0402 for the STM32F412), written for
//! this emulator: strict (every register a model does not implement is
//! reported), clocked from the RCC model through [`ClockTree`], and
//! scheduled by event time instead of per-batch ticks.
//!
//! Time is the core's cycle count (one instruction = one cycle at SYSCLK,
//! the timing model of the core). Every model converts cycles into its own
//! clock domain through the clock tree, which keeps one segment per SYSCLK
//! configuration, so a clock switch never rescales time already elapsed.
//!
//! New code of this repository.

pub mod rcc;
pub mod flash;
pub mod gpio;
pub mod exti;
pub mod usart;
pub mod i2c;
pub mod spi;
pub mod tim;
pub mod misc;

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use crate::system::System;

/// Clock domains a model can count in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    Sysclk,
    Hclk,
    Pclk1,
    Pclk2,
    /// Timer kernel clock of APB1 (x2 when APB1 is divided).
    Tim1,
    /// Timer kernel clock of APB2.
    Tim2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clocks {
    pub sysclk: u32,
    pub hclk: u32,
    pub pclk1: u32,
    pub pclk2: u32,
    pub tim1: u32,
    pub tim2: u32,
}

impl Clocks {
    pub const HSI_16MHZ: Clocks = Clocks {
        sysclk: 16_000_000,
        hclk: 16_000_000,
        pclk1: 16_000_000,
        pclk2: 16_000_000,
        tim1: 16_000_000,
        tim2: 16_000_000,
    };
    pub fn hz(&self, d: Domain) -> u32 {
        match d {
            Domain::Sysclk => self.sysclk,
            Domain::Hclk => self.hclk,
            Domain::Pclk1 => self.pclk1,
            Domain::Pclk2 => self.pclk2,
            Domain::Tim1 => self.tim1,
            Domain::Tim2 => self.tim2,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Segment {
    start_cycle: u64,
    /// Picoseconds elapsed at `start_cycle`.
    start_ps: u128,
    clocks: Clocks,
}

/// Piecewise clock configuration over core cycles. The core runs at HCLK
/// (one instruction per HCLK cycle); a configuration change opens a new
/// segment at the cycle it takes effect.
#[derive(Debug)]
pub struct ClockTree {
    segs: Vec<Segment>,
}

impl ClockTree {
    pub fn new(reset: Clocks) -> Self {
        Self { segs: vec![Segment { start_cycle: 0, start_ps: 0, clocks: reset }] }
    }

    pub fn current(&self) -> Clocks {
        self.segs.last().unwrap().clocks
    }

    /// Change the configuration from `cycle` on.
    pub fn set(&mut self, cycle: u64, clocks: Clocks) {
        let last = *self.segs.last().unwrap();
        if last.clocks == clocks {
            return;
        }
        let ps = Self::ps_in(&last, cycle);
        if cycle <= last.start_cycle {
            let l = self.segs.last_mut().unwrap();
            l.clocks = clocks;
        } else {
            self.segs.push(Segment { start_cycle: cycle, start_ps: ps, clocks });
        }
    }

    fn ps_in(seg: &Segment, cycle: u64) -> u128 {
        let dc = cycle.saturating_sub(seg.start_cycle) as u128;
        seg.start_ps + dc * 1_000_000_000_000u128 / seg.clocks.hclk as u128
    }

    fn seg_for(&self, cycle: u64) -> &Segment {
        let i = self.segs.partition_point(|s| s.start_cycle <= cycle);
        &self.segs[i.saturating_sub(1)]
    }

    /// Virtual time in picoseconds at `cycle`.
    pub fn ps(&self, cycle: u64) -> u128 {
        Self::ps_in(self.seg_for(cycle), cycle)
    }

    /// Virtual time in nanoseconds at `cycle`.
    pub fn ns(&self, cycle: u64) -> u64 {
        (self.ps(cycle) / 1000) as u64
    }

    /// First cycle at or after which virtual time reaches `ps`.
    pub fn cycle_at_ps(&self, ps: u128) -> u64 {
        let i = self.segs.partition_point(|s| s.start_ps <= ps);
        let s = &self.segs[i.saturating_sub(1)];
        let d = ps - s.start_ps;
        let num = d * s.clocks.hclk as u128;
        let den = 1_000_000_000_000u128;
        s.start_cycle + ((num + den - 1) / den) as u64
    }

    /// Ticks of `domain` elapsed from cycle `from` to cycle `to` (`to` >=
    /// `from`), exact across segments (floor of the elapsed time).
    pub fn ticks_between(&self, d: Domain, from: u64, to: u64) -> u64 {
        // Domain ticks are counted as floor(time * f), with time measured
        // from `from`; within one segment this is (to-from)*f/hclk.
        let mut acc_num: u128 = 0; // sum of cycles*f over segments, /hclk each
        let mut total: u64 = 0;
        let mut c = from;
        let i0 = self.segs.partition_point(|s| s.start_cycle <= from).saturating_sub(1);
        for (k, s) in self.segs.iter().enumerate().skip(i0) {
            let end = self.segs.get(k + 1).map(|n| n.start_cycle).unwrap_or(u64::MAX).min(to);
            if end <= c {
                continue;
            }
            let n = (end - c) as u128;
            let f = s.clocks.hz(d) as u128;
            let h = s.clocks.hclk as u128;
            acc_num += n * f;
            total += (acc_num / h) as u64;
            acc_num %= h;
            c = end;
            if c >= to {
                break;
            }
        }
        total
    }

    /// Smallest cycle `c >= from` with `ticks_between(d, from, c) >= ticks`,
    /// assuming the configuration current at `from` stays (events are
    /// rescheduled when the clock tree changes).
    pub fn cycles_for_ticks(&self, d: Domain, from: u64, ticks: u64) -> u64 {
        let s = self.seg_for(from);
        let f = s.clocks.hz(d) as u128;
        let h = s.clocks.hclk as u128;
        if f == 0 {
            return u64::MAX;
        }
        let need = ticks as u128 * h;
        from + ((need + f - 1) / f) as u64
    }
}

/// An I2C target attached to an I2C controller model.
pub trait I2cDevice {
    /// Address phase. `read` is the R/W bit. Return true to ACK.
    fn start(&mut self, sys: &System, read: bool) -> bool;
    /// A byte written by the controller. Return true to ACK.
    fn write(&mut self, sys: &System, byte: u8) -> bool;
    /// A byte read by the controller.
    fn read(&mut self, sys: &System) -> u8;
    /// STOP condition.
    fn stop(&mut self, _sys: &System) {}
}

/// A device on an SPI controller (full duplex, one byte per transfer).
pub trait SpiDevice {
    fn transfer(&mut self, sys: &System, mosi: u8) -> u8;
}

pub type I2cRef = Rc<RefCell<dyn I2cDevice>>;
pub type SpiRef = Rc<RefCell<dyn SpiDevice>>;

/// A byte on a serial line with the cycle it finished.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartByte {
    pub cycle: u64,
    pub byte: u8,
}

/// A change of a GPIO output level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinEvent {
    pub cycle: u64,
    pub port: u8,
    pub pin: u8,
    pub level: bool,
}

pub const PORTS: usize = 8;

/// Pin state shared by the GPIO models, EXTI/SYSCFG and the board.
#[derive(Clone, Copy, Debug, Default)]
pub struct PortState {
    pub moder: u32,
    pub otyper: u32,
    pub ospeedr: u32,
    pub pupdr: u32,
    pub odr: u32,
    pub lckr: u32,
    pub afr: [u32; 2],
    /// Level driven from outside (the board), per pin; `ext_mask` says
    /// which pins are driven. Undriven inputs follow their pull (pull-down
    /// or floating read 0, pull-up reads 1).
    pub ext_level: u32,
    pub ext_mask: u32,
}

impl PortState {
    pub fn mode(&self, pin: u8) -> u32 {
        (self.moder >> (2 * pin)) & 3
    }
    /// The level the pin is at (what IDR reads).
    pub fn level(&self, pin: u8) -> bool {
        let bit = 1u32 << pin;
        match self.mode(pin) {
            // Output: the pin follows ODR (push-pull) unless an open-drain
            // output is released and something outside drives it.
            1 => {
                if self.otyper & bit != 0 && self.odr & bit != 0 && self.ext_mask & bit != 0 {
                    self.ext_level & bit != 0
                } else {
                    self.odr & bit != 0
                }
            }
            _ => {
                if self.ext_mask & bit != 0 {
                    self.ext_level & bit != 0
                } else {
                    (self.pupdr >> (2 * pin)) & 3 == 1
                }
            }
        }
    }
    pub fn idr(&self) -> u32 {
        (0..16u8).fold(0, |a, p| a | (u32::from(self.level(p)) << p))
    }
}

/// EXTI controller state (lines 0..22 on the F412).
#[derive(Clone, Copy, Debug, Default)]
pub struct ExtiState {
    pub imr: u32,
    pub emr: u32,
    pub rtsr: u32,
    pub ftsr: u32,
    pub pr: u32,
}

/// State shared between F4 models and the board, outside the bus borrow.
pub struct F4Hub {
    pub clocks: RefCell<ClockTree>,
    pub ports: RefCell<[PortState; PORTS]>,
    pub exticr: RefCell<[u32; 4]>,
    pub exti: RefCell<ExtiState>,
    /// EXTI line -> NVIC IRQ (lines without a vector are 0xFFFF).
    pub exti_irq: [u16; 23],
    pub pin_events: RefCell<Vec<PinEvent>>,
    /// Bytes each USART finished transmitting (index 1..=6).
    pub uart_tx: RefCell<[Vec<UartByte>; 7]>,
    /// Bytes waiting to be received, with the cycle each may start
    /// arriving (index 1..=6).
    pub uart_rx: RefCell<[VecDeque<u8>; 7]>,
    pub i2c_devs: RefCell<[Vec<(u8, I2cRef)>; 4]>,
    pub spi_devs: RefCell<[Option<SpiRef>; 6]>,
    /// AIRCR SYSRESETREQ or IWDG expiry: the board must reset the chip.
    pub reset_request: std::cell::Cell<Option<&'static str>>,
    /// Level-sensitive interrupt sources currently asserted: (irq, source).
    pub irq_levels: RefCell<Vec<(u16, u32)>>,
    /// Board HSE frequency (0: no crystal fitted).
    pub hse_hz: std::cell::Cell<u32>,
    /// Timer TRGO levels by timer index, as transitions (cycle, level) in
    /// time order, for timers whose master mode is "enable" (MMS=001).
    pub trgo: RefCell<Vec<Vec<(u64, bool)>>>,
    /// FLASH_CR.PG: CPU stores into flash program it.
    pub flash_pg: std::cell::Cell<bool>,
    /// Number of programming accesses so far.
    pub flash_programmed: std::cell::Cell<u64>,
    /// Sector erases started by the flash model, applied by the runner to
    /// guest memory: (address, length).
    pub flash_erase_req: RefCell<Vec<(u32, u32)>>,
}

impl F4Hub {
    pub fn new(exti_irqs: &[u16]) -> Self {
        // F412 vector map of EXTI lines 0..4, 9_5, 15_10.
        let mut exti_irq = [0xFFFFu16; 23];
        if exti_irqs.len() >= 7 {
            for l in 0..5 {
                exti_irq[l] = exti_irqs[l];
            }
            for l in 5..10 {
                exti_irq[l] = exti_irqs[5];
            }
            for l in 10..16 {
                exti_irq[l] = exti_irqs[6];
            }
        }
        Self {
            clocks: RefCell::new(ClockTree::new(Clocks::HSI_16MHZ)),
            ports: RefCell::new([PortState::default(); PORTS]),
            exticr: RefCell::new([0; 4]),
            exti: RefCell::new(ExtiState::default()),
            exti_irq,
            pin_events: RefCell::new(Vec::new()),
            uart_tx: RefCell::new(Default::default()),
            uart_rx: RefCell::new(Default::default()),
            i2c_devs: RefCell::new(Default::default()),
            spi_devs: RefCell::new(Default::default()),
            reset_request: std::cell::Cell::new(None),
            irq_levels: RefCell::new(Vec::new()),
            hse_hz: std::cell::Cell::new(0),
            trgo: RefCell::new(vec![Vec::new(); 16]),
            flash_pg: std::cell::Cell::new(false),
            flash_programmed: std::cell::Cell::new(0),
            flash_erase_req: RefCell::new(Vec::new()),
        }
    }

    /// A level-sensitive interrupt source (`source` is a unique id, e.g. the
    /// peripheral base plus a line index) asserting or releasing `irq`. The
    /// NVIC pending bit follows the OR of all sources of that line: set
    /// while any asserts, cleared when the last one releases. (On silicon a
    /// line released before its handler starts still runs it once; here it
    /// does not. Handlers check their flags, so this only drops spurious
    /// entries.)
    pub fn irq_level(&self, sys: &System, irq: u16, source: u32, level: bool) {
        let any = {
            let mut v = self.irq_levels.borrow_mut();
            let pos = v.iter().position(|&(i, s)| i == irq && s == source);
            match (level, pos) {
                (true, None) => v.push((irq, source)),
                (false, Some(p)) => {
                    v.swap_remove(p);
                }
                _ => {}
            }
            v.iter().any(|&(i, _)| i == irq)
        };
        let mut nvic = sys.p.nvic.borrow_mut();
        if any {
            if !nvic.is_pending(irq as i32) {
                nvic.set_intr_pending(irq as i32);
            }
        } else if level == false {
            nvic.clear_pending(irq as i32);
        }
    }

    /// A GPIO input level seen by EXTI: raise the line on the configured
    /// edge when SYSCFG routes this port to it.
    pub fn pin_changed(&self, sys: &System, port: u8, pin: u8, old: bool, new: bool) {
        if old == new || pin > 15 {
            return;
        }
        let sel = (self.exticr.borrow()[(pin / 4) as usize] >> (4 * (pin % 4))) & 0xF;
        if sel != port as u32 {
            return;
        }
        let bit = 1u32 << pin;
        let mut e = self.exti.borrow_mut();
        let edge = if new { e.rtsr & bit != 0 } else { e.ftsr & bit != 0 };
        if edge {
            e.pr |= bit;
            if e.imr & bit != 0 {
                let irq = self.exti_irq[pin as usize];
                if irq != 0xFFFF {
                    sys.p.nvic.borrow_mut().set_intr_pending(irq as i32);
                }
            }
        }
    }

    /// Drive pin `pin` of `port` from outside at the current time.
    pub fn drive_pin(&self, sys: &System, port: u8, pin: u8, level: Option<bool>) {
        let (old, new) = {
            let mut ports = self.ports.borrow_mut();
            let p = &mut ports[port as usize];
            let old = p.level(pin);
            let bit = 1u32 << pin;
            match level {
                Some(l) => {
                    p.ext_mask |= bit;
                    if l { p.ext_level |= bit } else { p.ext_level &= !bit }
                }
                None => p.ext_mask &= !bit,
            }
            (old, p.level(pin))
        };
        self.pin_changed(sys, port, pin, old, new);
    }

    pub fn level(&self, port: u8, pin: u8) -> bool {
        self.ports.borrow()[port as usize].level(pin)
    }

    /// TRGO level of timer `idx` at cycle `c`.
    pub fn trgo_at(&self, idx: usize, c: u64) -> bool {
        let t = self.trgo.borrow();
        let v = &t[idx];
        let i = v.partition_point(|&(at, _)| at <= c);
        i > 0 && v[i - 1].1
    }

    /// Record a TRGO transition of timer `idx` at cycle `c`.
    pub fn trgo_set(&self, idx: usize, c: u64, level: bool) {
        let mut t = self.trgo.borrow_mut();
        let v = &mut t[idx];
        if v.last().map(|x| x.1) != Some(level) {
            v.push((c, level));
            if v.len() > 4096 {
                v.drain(..2048);
            }
        }
    }

    pub fn now(sys: &System) -> u64 {
        sys.effective_instruction_count()
    }
}
