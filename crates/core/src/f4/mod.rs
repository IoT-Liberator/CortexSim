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
pub mod dma;
pub mod exti;
pub mod rtc;
pub mod usart;
pub mod i2c;
pub mod spi;
pub mod tim;
pub mod misc;
pub mod signals;
pub mod adc;
pub mod extra;
#[cfg(test)]
mod tests;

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
    /// Counts the changes, for models that cache times.
    version: u64,
}

impl ClockTree {
    pub fn new(reset: Clocks) -> Self {
        Self { segs: vec![Segment { start_cycle: 0, start_ps: 0, clocks: reset }], version: 0 }
    }

    pub fn version(&self) -> u64 {
        self.version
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
        self.version += 1;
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

/// What goes wrong once on an I2C bus, in the middle of a transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum I2cError {
    /// Another level on SDA than the one sent: arbitration lost.
    Arbitration,
    /// A START or STOP where none belongs: bus error.
    Misplaced,
}

impl I2cError {
    /// Set `BERR` or `ARLO` of a status register, `LOSTARB` on the GD32.
    pub(crate) fn note(self, status: &mut u32) {
        let bit = match self {
            Self::Misplaced => 8,
            Self::Arbitration => 9,
        };
        *status |= 1 << bit;
    }
}

/// Faults of one I2C bus, set by a test. Without them the bus is as wired.
#[derive(Clone, Copy, Debug, Default)]
pub struct I2cFault {
    /// SCL and SDA. Pulled up outside the chip.
    pub pins: Option<((u8, u8), (u8, u8))>,
    /// A device holds SDA low until it has seen this many clocks more.
    pub held: u32,
    /// The controller takes the free bus for busy, until its software reset.
    pub stuck: bool,
    /// For the next byte of a transfer.
    pub error: Option<I2cError>,
}

/// A device on an SPI controller (full duplex, one byte per transfer).
pub trait SpiDevice {
    fn transfer(&mut self, sys: &System, mosi: u8) -> u8;
    /// Chip select driven by the controller itself (RTL8762C model only).
    fn select(&mut self, _sys: &System, _on: bool) {}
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

/// What a pin carries: a steady level, or a periodic waveform (a timer
/// channel in PWM mode). Times are picoseconds of virtual time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wave {
    Level(bool),
    /// High for `high_ps` from each rising edge, one every `period_ps`,
    /// one of them at `rise_ps`.
    Periodic { rise_ps: u64, period_ps: u64, high_ps: u64 },
}

impl Wave {
    pub fn freq_hz(&self) -> f64 {
        match *self {
            Wave::Periodic { period_ps, .. } if period_ps > 0 => 1e12 / period_ps as f64,
            _ => 0.0,
        }
    }
    /// Fraction of time high (0..=1).
    pub fn duty(&self) -> f64 {
        match *self {
            Wave::Level(l) => f64::from(u8::from(l)),
            Wave::Periodic { period_ps, high_ps, .. } => high_ps as f64 / period_ps.max(1) as f64,
        }
    }
    /// Level at time `t_ps` (not before the wave started).
    pub fn level_at(&self, t_ps: u64) -> bool {
        match *self {
            Wave::Level(l) => l,
            Wave::Periodic { rise_ps, period_ps, high_ps } => {
                let p = period_ps.max(1);
                let d = (t_ps as i128 - rise_ps as i128).rem_euclid(p as i128) as u64;
                d < high_ps
            }
        }
    }
}

/// A change of what a timer-capable pin carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WaveEvent {
    pub cycle: u64,
    pub port: u8,
    pub pin: u8,
    pub wave: Wave,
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
    /// Progress of the LCKR lock sequence (writes seen).
    pub lock_step: u8,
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
            // Analog: the Schmitt trigger is off and reads 0, pulls are
            // disconnected (RM0402 §7.3.12).
            3 => false,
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
    pub swier: u32,
}

/// The reset flags after another reset: they add up until firmware clears them, but a
/// power-on reset (bit 27 on every family) leaves only its own.
pub fn flags_after(kept: u32, new: u32) -> u32 {
    const POWER_ON: u32 = 1 << 27;
    if new & POWER_ON != 0 {
        new
    } else {
        kept | new
    }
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
    /// Bit n: USARTn transmits in zero time (a simulator-only log
    /// channel, as Renode's UARTs behave); otherwise at the BRR rate.
    pub uart_instant_tx: std::cell::Cell<u8>,
    /// USARTs (bit per index) whose receiver keeps every received byte
    /// in an unbounded FIFO instead of setting ORE (RXNE stays up while
    /// it holds bytes), and whose bytes arrive at the other end's line
    /// rate (115200 8N1) whatever BRR says. Not the part's behaviour:
    /// Renode 1.16.1's UART works this way, and the firmware repository's
    /// update stand-ins rely on it (they poll RXNE once per 1 ms tick and
    /// keep the reset clock, so their BRR gives 32.9 kBd, not 115200).
    pub uart_rx_fifo: std::cell::Cell<u8>,
    /// RTCCLK in Hz as RCC selects it (0: no clock or RTCEN clear).
    pub rtc_hz: std::cell::Cell<u32>,
    /// LSE crystal on the board (Hz; 0: none, LSERDY never sets).
    pub lse_hz: std::cell::Cell<u32>,
    /// Backup domain resets (RCC_BDCR.BDRST) so far; the RTC resets
    /// itself when it sees a new one.
    pub backup_resets: std::cell::Cell<u32>,
    /// PWR_CR.DBP: backup-domain registers (RTC, BKP, RCC_BDCR) writable.
    pub backup_writable: std::cell::Cell<bool>,
    /// TIMx_CR2.MMS of each timer (by timer number).
    pub tim_mms: std::cell::Cell<[u8; 16]>,
    /// DMA request lines asserted now (bit per [`dma::Request`]).
    pub dma_requests: std::cell::Cell<u32>,
    /// RCC_CSR reset flags a system reset in progress adds.
    pub reset_flags: std::cell::Cell<u32>,
    pub i2c_devs: RefCell<[Vec<(u8, I2cRef)>; 4]>,
    pub i2c_faults: std::cell::Cell<[I2cFault; 4]>,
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
    /// Sector erases started: (address, length, start cycle, end cycle).
    pub flash_erase_req: RefCell<Vec<(u32, u32, u64, u64)>>,
    /// Timer channel pins of the chip.
    pub timer_pins: std::cell::Cell<&'static [crate::chip::TimPin]>,
    /// Current output of each timer signal (index timer, then CH1-CH4 at
    /// 0-3 and CH1N-CH3N at 4-6).
    pub tim_wave: RefCell<[[Wave; 8]; 18]>,
    /// Changes of what timer-capable pins carry, in time order.
    pub wave_events: RefCell<Vec<WaveEvent>>,
    /// Signals between models beside the bus, and analog inputs.
    pub sig: signals::Signals,
    /// State of the STM32F0 models.
    pub f0: crate::f0::F0Hub,
    /// State only the GD32F30x models use.
    pub gd: crate::gd32f30x::Shared,
    /// State only the RTL8762C models use.
    pub rtl: crate::rtl8762c::Shared,
}

impl F4Hub {
    pub fn new(chip: Option<&crate::chip::ChipDesc>) -> Self {
        let mut exti_irq = [0xFFFFu16; 23];
        if let Some(c) = chip {
            for (l, irq) in exti_irq.iter_mut().enumerate() {
                *irq = c.exti_irq(l as u8);
            }
        }
        Self {
            clocks: RefCell::new(ClockTree::new(chip.map_or(Clocks::HSI_16MHZ, |c| c.reset_clocks))),
            ports: RefCell::new([PortState::default(); PORTS]),
            exticr: RefCell::new([0; 4]),
            exti: RefCell::new(ExtiState::default()),
            exti_irq,
            pin_events: RefCell::new(Vec::new()),
            uart_tx: RefCell::new(Default::default()),
            uart_rx: RefCell::new(Default::default()),
            uart_instant_tx: std::cell::Cell::new(0),
            uart_rx_fifo: std::cell::Cell::new(0),
            reset_flags: std::cell::Cell::new(0),
            rtc_hz: std::cell::Cell::new(0),
            lse_hz: std::cell::Cell::new(0),
            backup_writable: std::cell::Cell::new(false),
            backup_resets: std::cell::Cell::new(0),
            dma_requests: std::cell::Cell::new(0),
            tim_mms: std::cell::Cell::new([0; 16]),
            i2c_devs: RefCell::new(Default::default()),
            i2c_faults: Default::default(),
            spi_devs: RefCell::new(Default::default()),
            reset_request: std::cell::Cell::new(None),
            irq_levels: RefCell::new(Vec::new()),
            hse_hz: std::cell::Cell::new(0),
            trgo: RefCell::new(vec![Vec::new(); 16]),
            flash_pg: std::cell::Cell::new(false),
            flash_programmed: std::cell::Cell::new(0),
            flash_erase_req: RefCell::new(Vec::new()),
            timer_pins: std::cell::Cell::new(&[]),
            tim_wave: RefCell::new([[Wave::Level(false); 8]; 18]),
            wave_events: RefCell::new(Vec::new()),
            sig: Default::default(),
            f0: crate::f0::F0Hub::new(chip),
            gd: Default::default(),
            rtl: crate::rtl8762c::Shared::new(chip),
        }
    }

    /// The timer channel routed to a pin by its alternate function.
    pub fn pin_timer(&self, port: u8, pin: u8) -> Option<(u8, u8)> {
        let ports = self.ports.borrow();
        let s = &ports[port as usize];
        if s.mode(pin) != 2 {
            return None;
        }
        let af = ((s.afr[(pin / 8) as usize] >> (4 * (pin % 8))) & 0xF) as u8;
        self.timer_pins
            .get()
            .iter()
            .find(|t| t.port == port && t.pin == pin && t.af == af)
            .map(|t| (t.timer, t.channel))
    }

    /// What pin `pin` of `port` carries now.
    pub fn pin_wave(&self, port: u8, pin: u8) -> Wave {
        if let Some((t, c)) = self.pin_timer(port, pin) {
            if c < 8 {
                return self.tim_wave.borrow()[t as usize][c as usize];
            }
        }
        Wave::Level(self.level(port, pin))
    }

    /// A timer channel's output changed at `cycle`.
    pub fn set_tim_wave(&self, timer: u8, channel: u8, cycle: u64, wave: Wave) {
        {
            let mut w = self.tim_wave.borrow_mut();
            if w[timer as usize][channel as usize] == wave {
                return;
            }
            w[timer as usize][channel as usize] = wave;
        }
        for t in self.timer_pins.get() {
            if t.timer == timer && t.channel == channel && self.pin_timer(t.port, t.pin) == Some((timer, channel)) {
                self.wave_events.borrow_mut().push(WaveEvent { cycle, port: t.port, pin: t.pin, wave });
            }
        }
    }

    /// Picoseconds of virtual time at `cycle`.
    pub fn ps(&self, cycle: u64) -> u64 {
        self.clocks.borrow().ps(cycle) as u64
    }

    /// A level-sensitive interrupt source (`source` is a unique id, e.g. the
    /// peripheral base plus a line index) asserting or releasing `irq`. The
    /// NVIC pending bit follows the OR of all sources of that line: set
    /// while any asserts, cleared when the last one releases. (On silicon a
    /// line released before its handler starts still runs it once; here it
    /// does not. Handlers check their flags, so this only drops spurious
    /// entries.) A request nobody here made, one that software pended through
    /// ISPR or STIR, stays: only a line that was up is released.
    pub fn irq_level(&self, sys: &System, irq: u16, source: u32, level: bool) {
        let (was, any) = {
            let mut v = self.irq_levels.borrow_mut();
            let was = v.iter().any(|&(i, _)| i == irq);
            let pos = v.iter().position(|&(i, s)| i == irq && s == source);
            match (level, pos) {
                (true, None) => v.push((irq, source)),
                (false, Some(p)) => {
                    v.swap_remove(p);
                }
                _ => {}
            }
            (was, v.iter().any(|&(i, _)| i == irq))
        };
        let mut nvic = sys.p.nvic.borrow_mut();
        if any {
            if !nvic.is_pending(irq as i32) {
                nvic.set_intr_pending(irq as i32);
            }
        } else if was {
            nvic.clear_pending(irq as i32);
        }
    }

    fn i2c_fault(&self, bus: usize, f: impl FnOnce(&mut I2cFault)) -> I2cFault {
        let mut all = self.i2c_faults.get();
        f(&mut all[bus]);
        self.i2c_faults.set(all);
        all[bus]
    }

    /// The pins of a bus, high while nobody pulls them.
    pub fn i2c_wire(&self, sys: &System, bus: usize, scl: (u8, u8), sda: (u8, u8)) {
        self.i2c_fault(bus, |f| f.pins = Some((scl, sda)));
        self.drive_pin(sys, scl.0, scl.1, Some(true));
        self.drive_pin(sys, sda.0, sda.1, Some(true));
    }

    /// A device holds SDA low from now on, until it has seen `clocks` more
    /// (`u32::MAX`: for good). 0 lets go.
    pub fn i2c_hold(&self, sys: &System, bus: usize, clocks: u32) {
        let f = self.i2c_fault(bus, |f| f.held = clocks);
        if let Some((_, sda)) = f.pins {
            self.drive_pin(sys, sda.0, sda.1, Some(clocks == 0));
        }
    }

    /// The controller sees a busy bus until its software reset.
    pub fn i2c_stick(&self, bus: usize) {
        self.i2c_fault(bus, |f| f.stuck = true);
    }

    /// One error in the next byte of a transfer.
    pub fn i2c_strike(&self, bus: usize, error: I2cError) {
        self.i2c_fault(bus, |f| f.error = Some(error));
    }

    /// A STOP after a received byte that was acknowledged. The device already
    /// sends the next one, `byte`. With its first bit low there is no STOP: SDA
    /// stays low until a bit is high, and the controller keeps the bus busy.
    pub(crate) fn i2c_overrun(&self, sys: &System, bus: usize, byte: u8) -> bool {
        let low = byte.leading_zeros();
        if low > 0 {
            self.i2c_stick(bus);
            self.i2c_hold(sys, bus, low);
        }
        low > 0
    }

    /// Whether a master sees the bus taken by others.
    pub(crate) fn i2c_taken(&self, bus: usize) -> bool {
        let f = self.i2c_faults.get()[bus];
        f.stuck || f.held > 0
    }

    pub(crate) fn i2c_unstick(&self, bus: usize) {
        self.i2c_fault(bus, |f| f.stuck = false);
    }

    /// The error that hits the byte ending now. A held SDA loses arbitration.
    pub(crate) fn i2c_error(&self, bus: usize) -> Option<I2cError> {
        let mut e = None;
        let f = self.i2c_fault(bus, |f| e = f.error.take());
        e.or((f.held > 0).then_some(I2cError::Arbitration))
    }

    /// A rising edge of SCL that the firmware makes with the pin as an output.
    fn i2c_clock(&self, sys: &System, port: u8, pin: u8) {
        for bus in 0..4 {
            let f = self.i2c_faults.get()[bus];
            if f.held == 0 || f.held == u32::MAX || f.pins.is_none_or(|p| p.0 != (port, pin)) {
                continue;
            }
            if self.ports.borrow()[port as usize].mode(pin) == 1 {
                self.i2c_hold(sys, bus, f.held - 1);
            }
        }
    }

    /// A GPIO input level seen by EXTI: raise the line on the configured
    /// edge when SYSCFG routes this port to it.
    pub fn pin_changed(&self, sys: &System, port: u8, pin: u8, old: bool, new: bool) {
        if old == new || pin > 15 {
            return;
        }
        let now = Self::now(sys);
        self.sig.emit(sys, now, signals::HwEvent::Pin { port, pin, level: new });
        if new {
            self.i2c_clock(sys, port, pin);
        }
        if new && matches!((port, pin, self.sig.wkup_pins.get()), (0, 0, 1 | 3 | 5 | 7) | (2, 0, 2 | 3 | 6 | 7) | (2, 1, 4..=7)) {
            self.sig.wkup_edge.set(true);
        }
        if self.f0.on {
            self.f0.pin_edge(sys, port, pin, new);
        }
        let sel = (self.exticr.borrow()[(pin / 4) as usize] >> (4 * (pin % 4))) & 0xF;
        if sel != port as u32 {
            return;
        }
        let bit = 1u32 << pin;
        let edge = {
            let e = self.exti.borrow();
            if new { e.rtsr & bit != 0 } else { e.ftsr & bit != 0 }
        };
        if edge {
            self.exti_raise(sys, pin);
        }
    }

    /// A selected edge on EXTI line `line`: PR is set, the event output
    /// (EMR) wakes a WFE, an unmasked line interrupts and triggers whoever
    /// listens (the ADC).
    pub(crate) fn exti_raise(&self, sys: &System, line: u8) {
        let bit = 1u32 << line;
        let (imr, emr) = {
            let mut e = self.exti.borrow_mut();
            e.pr |= bit;
            (e.imr, e.emr)
        };
        if imr & bit != 0 {
            let irq = self.exti_irq[line as usize];
            if irq != 0xFFFF {
                sys.p.nvic.borrow_mut().set_intr_pending(irq as i32);
            }
        }
        if emr & bit != 0 {
            if self.f0.on {
                self.f0.event.set(true);
            } else {
                self.sig.cpu_event.set(true);
            }
            sys.request_resched();
        }
        if (emr | imr) & bit != 0 {
            self.sig.emit(sys, Self::now(sys), signals::HwEvent::Exti { line });
        }
    }

    /// A rising edge on an internal EXTI line (RTC alarm 17, tamper and
    /// time stamp 21, wake-up 22).
    pub fn exti_internal_edge(&self, sys: &System, line: u8) {
        if matches!(line, 17 | 21 | 22) {
            self.sig.rtc_edge.set(true);
        }
        if self.exti.borrow().rtsr & (1 << line) != 0 {
            self.exti_raise(sys, line);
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
