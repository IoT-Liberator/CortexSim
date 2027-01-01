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

pub use crate::soc::device::{I2cDevice, I2cError, I2cFault, I2cRef, SpiDevice, SpiRef, UartByte};
pub use crate::soc::pin::{PinEvent, Wave, WaveEvent};
use crate::st::{ExtiState, PortState, PORTS};
use crate::soc::Soc;
use crate::system::System;

/// State shared between F4 models and the board, outside the bus borrow.
pub struct F4Hub {
    pub ports: RefCell<[PortState; PORTS]>,
    pub exticr: RefCell<[u32; 4]>,
    pub exti: RefCell<ExtiState>,
    /// EXTI line -> NVIC IRQ (lines without a vector are 0xFFFF).
    pub exti_irq: [u16; 23],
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
    /// RCC_CSR reset flags a system reset in progress adds.
    pub reset_flags: std::cell::Cell<u32>,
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
    /// Signals between models beside the bus, and analog inputs.
    pub sig: signals::Signals,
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
            ports: RefCell::new([PortState::default(); PORTS]),
            exticr: RefCell::new([0; 4]),
            exti: RefCell::new(ExtiState::default()),
            exti_irq,
            uart_tx: RefCell::new(Default::default()),
            uart_rx: RefCell::new(Default::default()),
            uart_instant_tx: std::cell::Cell::new(0),
            uart_rx_fifo: std::cell::Cell::new(0),
            reset_flags: std::cell::Cell::new(0),
            rtc_hz: std::cell::Cell::new(0),
            lse_hz: std::cell::Cell::new(0),
            backup_writable: std::cell::Cell::new(false),
            backup_resets: std::cell::Cell::new(0),
            tim_mms: std::cell::Cell::new([0; 16]),
            hse_hz: std::cell::Cell::new(0),
            trgo: RefCell::new(vec![Vec::new(); 16]),
            flash_pg: std::cell::Cell::new(false),
            flash_programmed: std::cell::Cell::new(0),
            flash_erase_req: RefCell::new(Vec::new()),
            timer_pins: std::cell::Cell::new(&[]),
            tim_wave: RefCell::new([[Wave::Level(false); 8]; 18]),
            sig: Default::default(),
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
    pub fn set_tim_wave(&self, soc: &Soc, timer: u8, channel: u8, cycle: u64, wave: Wave) {
        {
            let mut w = self.tim_wave.borrow_mut();
            if w[timer as usize][channel as usize] == wave {
                return;
            }
            w[timer as usize][channel as usize] = wave;
        }
        for t in self.timer_pins.get() {
            if t.timer == timer && t.channel == channel && self.pin_timer(t.port, t.pin) == Some((timer, channel)) {
                soc.wave_events.borrow_mut().push(WaveEvent { cycle, port: t.port, pin: t.pin, wave });
            }
        }
    }

    /// The pins of a bus, high while nobody pulls them.
    pub fn i2c_wire(&self, sys: &System, bus: usize, scl: (u8, u8), sda: (u8, u8)) {
        sys.p.soc.i2c_fault(bus, |f| f.pins = Some((scl, sda)));
        self.drive_pin(sys, scl.0, scl.1, Some(true));
        self.drive_pin(sys, sda.0, sda.1, Some(true));
    }

    /// A device holds SDA low from now on, until it has seen `clocks` more
    /// (`u32::MAX`: for good). 0 lets go.
    pub fn i2c_hold(&self, sys: &System, bus: usize, clocks: u32) {
        let f = sys.p.soc.i2c_fault(bus, |f| f.held = clocks);
        if let Some((_, sda)) = f.pins {
            self.drive_pin(sys, sda.0, sda.1, Some(clocks == 0));
        }
    }

    /// A STOP after a received byte that was acknowledged. The device already
    /// sends the next one, `byte`. With its first bit low there is no STOP: SDA
    /// stays low until a bit is high, and the controller keeps the bus busy.
    pub(crate) fn i2c_overrun(&self, sys: &System, bus: usize, byte: u8) -> bool {
        let low = byte.leading_zeros();
        if low > 0 {
            sys.p.soc.i2c_stick(bus);
            self.i2c_hold(sys, bus, low);
        }
        low > 0
    }

    /// A rising edge of SCL that the firmware makes with the pin as an output.
    fn i2c_clock(&self, sys: &System, port: u8, pin: u8) {
        for bus in 0..4 {
            let f = sys.p.soc.i2c_faults.get()[bus];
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
        let now = Soc::now(sys);
        self.sig.emit(sys, now, signals::HwEvent::Pin { port, pin, level: new });
        if new {
            self.i2c_clock(sys, port, pin);
        }
        if new && matches!((port, pin, self.sig.wkup_pins.get()), (0, 0, 1 | 3 | 5 | 7) | (2, 0, 2 | 3 | 6 | 7) | (2, 1, 4..=7)) {
            self.sig.wkup_edge.set(true);
        }
        if sys.p.f0.on {
            sys.p.f0.pin_edge(sys, port, pin, new);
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
            if sys.p.f0.on {
                sys.p.f0.event.set(true);
            } else {
                sys.p.soc.cpu_event.set(true);
            }
            sys.request_resched();
        }
        if (emr | imr) & bit != 0 {
            self.sig.emit(sys, Soc::now(sys), signals::HwEvent::Exti { line });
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

}
