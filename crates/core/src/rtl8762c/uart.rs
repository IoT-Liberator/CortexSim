//! UART0. Partly like a 16550: divisor latch, interrupt identity and line
//! status are where a 16550 with word-spaced registers has them; data, the
//! fractional rate and the idle detector are not.
//!
//! FW: offsets, bits and values come from facts about how one application
//! uses the block (see docs/chips/RTL8762C.md), 16550 marks what the public
//! 16550 register description adds. What neither covers is reported.
//!
//! Assumed, nobody confirmed it (INFERRED):
//! - bit time = divisor * (`OVERSAMPLE` + 5 + ones in `ADJUST` / 11) input
//!   clocks. The one known setting then gives 115183 Bd from 40 MHz, 0.02 %
//!   off 115200;
//! - frame format 1 is 8 data bits, no parity, one stop bit;
//! - both FIFOs hold 16 bytes, as on a 16550;
//! - the line counts as idle [`IDLE_BITS`] bit times after the last frame;
//! - registers start at 0.
//!
//! Bit 3 of the FIFO control selects the DMA mode of the request pins on a
//! 16550. The requests here follow the levels at 0x28 either way.
//!
//! The two flow-control bits of the modem register are stored and do
//! nothing. New code of this repository.

use super::{narrow, Req};
use crate::f4::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::collections::VecDeque;

/// See the module text.
pub const IDLE_BITS: u64 = 20;
const FIFO: usize = 16;

const DLAB: u32 = 1 << 7;
/// Rate register at 0x20: pulse that forgets the idle state.
const CLEAR_IDLE: u32 = 1 << 3;
const IDLE_ENABLE: u32 = 1 << 31;
const RX_DMA: u32 = 1 << 2;

/// A byte on the wire: cycle of its start bit and of the end of its stop bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WireByte {
    pub start: u64,
    pub end: u64,
    pub byte: u8,
}

/// The wire side, outside the bus borrow.
#[derive(Default)]
pub struct Line {
    /// Towards the chip: earliest cycle of the start bit, byte.
    pub to_chip: VecDeque<(u64, u8)>,
    /// From the chip, in order.
    pub from_chip: Vec<WireByte>,
    /// Bytes that arrived while the receive FIFO was full.
    pub overruns: u64,
    /// Bit rate the registers give now (0: not set up).
    pub baud: u32,
}

#[derive(Default)]
struct State {
    divisor: u32,
    int_enable: u32,
    line_ctl: u32,
    modem: u32,
    adjust: u32,
    rate: u32,
    dma: u32,
    idle_ctl: u32,
    idle_mask: u32,
    level: u32,
    rx: VecDeque<u8>,
    overrun: bool,
    /// The byte arriving now and its end.
    arriving: Option<(u64, u8)>,
    /// Last end of a frame received, until idle is seen or forgotten.
    quiet_since: Option<u64>,
    last_rx_end: u64,
    idle: bool,
    /// FIFO threshold or time-out bookkeeping: the last FIFO activity.
    touched: u64,
    /// Ends of the bytes queued for sending.
    tx: VecDeque<u64>,
}

pub struct Uart {
    base: u32,
    irq: u16,
    s: State,
}

impl Uart {
    pub fn new(base: u32, irq: u16) -> Self {
        Uart { base, irq, s: State::default() }
    }

    /// Input clocks of `bits` bit times, times 11.
    fn clocks_x11(&self, bits: u64) -> u64 {
        let per_bit = 11 * u64::from((self.s.rate >> 4 & 15) + 5) + u64::from((self.s.adjust >> 16 & 0x7FF).count_ones());
        bits * u64::from(self.s.divisor) * per_bit
    }
    fn cycles(&self, sys: &System, bits: u64) -> u64 {
        let hclk = u64::from(sys.p.f4.clocks.borrow().current().hclk);
        let hz = u64::from(sys.p.f4.rtl.uart_hz.get());
        (self.clocks_x11(bits) * hclk).div_ceil(11 * hz)
    }
    /// Frames can be sent and received.
    fn ready(&self) -> bool {
        self.s.divisor != 0 && self.s.line_ctl == 1
    }

    fn sync(&mut self, sys: &System, now: u64) {
        while self.s.tx.front().is_some_and(|t| *t <= now) {
            self.s.tx.pop_front();
        }
        if !self.ready() {
            return;
        }
        let frame = self.cycles(sys, 10);
        let quiet = self.cycles(sys, IDLE_BITS);
        let mut line = sys.p.f4.rtl.uart.borrow_mut();
        loop {
            if self.s.arriving.is_none() {
                // Taken from the wire only once its start bit is due.
                let Some(&(at, b)) = line.to_chip.front() else { break };
                let start = at.max(self.s.last_rx_end);
                if start > now {
                    break;
                }
                line.to_chip.pop_front();
                self.idle_until(start, quiet);
                self.s.arriving = Some((start + frame, b));
            }
            let Some((end, b)) = self.s.arriving.filter(|a| a.0 <= now) else { break };
            self.s.arriving = None;
            self.s.last_rx_end = end;
            self.s.quiet_since = Some(end);
            self.s.touched = end;
            if self.s.rx.len() < FIFO {
                self.s.rx.push_back(b);
            } else {
                self.s.overrun = true;
                line.overruns += 1;
            }
        }
        if self.s.arriving.is_none() {
            self.idle_until(now, quiet);
        }
    }

    /// The line was quiet up to `t`.
    fn idle_until(&mut self, t: u64, quiet: u64) {
        if self.s.quiet_since.is_some_and(|q| t >= q + quiet) {
            self.s.idle = true;
            self.s.quiet_since = None;
        }
    }

    /// Four frame times without FIFO activity (16550).
    fn timeout_at(&self, sys: &System) -> Option<u64> {
        let below = !self.s.rx.is_empty() && self.s.rx.len() < self.level();
        (below && self.s.int_enable & 1 != 0 && self.ready()).then(|| self.s.touched + self.cycles(sys, 40))
    }
    fn level(&self) -> usize {
        self.s.level.max(1) as usize
    }
    /// Interrupt identity as a 16550 codes it, bit 0 set for none.
    fn identity(&self, sys: &System, now: u64) -> u32 {
        let e = self.s.int_enable;
        if e & 4 != 0 && self.s.overrun {
            6
        } else if e & 1 != 0 && self.s.rx.len() >= self.level() {
            4
        } else if self.timeout_at(sys).is_some_and(|t| t <= now) {
            0xC
        } else {
            1
        }
    }

    fn update(&self, sys: &System, now: u64) {
        let up = self.identity(sys, now) != 1 || self.s.idle && self.s.idle_ctl & IDLE_ENABLE != 0;
        sys.p.f4.irq_level(sys, self.irq, self.base, up);
        let n = self.s.rx.len() as u32;
        let on = self.s.dma & RX_DMA != 0;
        sys.p.f4.rtl.request(sys, Req::Uart0Rx, on && n >= (self.s.dma >> 8 & 0x3F).max(1), on && n > 0);
    }

    fn store(&mut self, sys: &System, offset: u32, v: u32, now: u64) -> bool {
        let dlab = self.s.line_ctl & DLAB != 0;
        match offset {
            0x00 if dlab => self.s.divisor = self.s.divisor & 0xFF00 | v & 0xFF,
            0x04 if dlab => self.s.divisor = self.s.divisor & 0xFF | (v & 0xFF) << 8,
            // Received data (1) and line status (4) interrupts.
            0x04 if v & !5 == 0 => self.s.int_enable = v,
            0x08 if v & !0x3F0F == 0 => {
                if v & 2 != 0 {
                    self.s.rx.clear();
                    self.s.overrun = false;
                }
                // Resetting the transmit FIFO cannot recall what is on its
                // way in this model.
                if v & 4 != 0 && !self.s.tx.is_empty() {
                    return false;
                }
                self.s.level = v >> 8 & 0x3F;
            }
            0x0C if v & !(DLAB | 1) == 0 => self.s.line_ctl = v,
            0x10 if v & !0x22 == 0 => self.s.modem = v,
            0x1C if v & !0x07FF_0000 == 0 => self.s.adjust = v,
            0x20 if v & !0xF8 == 0 => {
                if v & CLEAR_IDLE != 0 {
                    self.forget_idle();
                }
                self.s.rate = v;
            }
            0x24 => {
                if !self.ready() || dlab || self.s.tx.len() >= FIFO {
                    return false;
                }
                let start = self.s.tx.back().copied().unwrap_or(now).max(now);
                let end = start + self.cycles(sys, 10);
                self.s.tx.push_back(end);
                sys.p.f4.rtl.uart.borrow_mut().from_chip.push(WireByte { start, end, byte: v as u8 });
            }
            // Bit 0 has no known meaning; bit 1 asks for transmit DMA,
            // which nothing known uses.
            0x28 if v & !0x3FFE == 0 => self.s.dma = v,
            0x40 if v & !(IDLE_ENABLE | 0xF) == 0 => self.s.idle_ctl = v,
            // Software writes the flag to 1 when it is done with it.
            0x44 if v == 1 => self.forget_idle(),
            0x48 if v < 2 => {
                if v & 1 != 0 {
                    self.forget_idle();
                }
                self.s.idle_mask = v;
            }
            _ => return false,
        }
        true
    }
    fn forget_idle(&mut self) {
        self.s.idle = false;
        self.s.quiet_since = None;
    }

    fn load(&mut self, sys: &System, offset: u32, now: u64) -> Option<u32> {
        let dlab = self.s.line_ctl & DLAB != 0;
        Some(match offset {
            0x00 if dlab => self.s.divisor & 0xFF,
            0x04 if dlab => self.s.divisor >> 8,
            0x04 => self.s.int_enable,
            0x08 => self.identity(sys, now),
            0x0C => self.s.line_ctl,
            0x10 => self.s.modem,
            0x14 => {
                let idle = self.s.tx.is_empty();
                u32::from(!self.s.rx.is_empty()) | u32::from(std::mem::take(&mut self.s.overrun)) << 1 | if idle { 0x60 } else { 0 }
            }
            0x1C => self.s.adjust,
            0x20 => self.s.rate,
            0x24 => {
                self.s.touched = now;
                // An empty FIFO: what the register then holds is unknown.
                self.s.rx.pop_front()?.into()
            }
            0x28 => self.s.dma,
            0x40 => self.s.idle_ctl,
            0x44 => u32::from(self.s.idle),
            0x48 => self.s.idle_mask,
            _ => return None,
        })
    }
}

impl Peripheral for Uart {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = F4Hub::now(sys);
        self.sync(sys, now);
        let v = if sys.p.f4.rtl.uart0_clocked() { self.load(sys, offset, now) } else { None };
        self.update(sys, now);
        v.unwrap_or_else(|| {
            sys.strict_unmodelled(self.base + offset, false);
            0
        })
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        self.sync(sys, now);
        if !sys.p.f4.rtl.uart0_clocked() || !self.store(sys, offset, v, now) {
            return sys.strict_unmodelled(self.base + offset, true);
        }
        let ticks = self.clocks_x11(1);
        let baud = if ticks == 0 { 0 } else { (11 * u64::from(sys.p.f4.rtl.uart_hz.get()) / ticks) as u32 };
        sys.p.f4.rtl.uart.borrow_mut().baud = baud;
        self.update(sys, now);
        sys.request_resched();
    }
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !narrow(sys, self.base + offset, size, offset == 0x24) {
            self.write(sys, offset, v)
        }
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        if !self.ready() {
            return None;
        }
        let line = sys.p.f4.rtl.uart.borrow();
        let arrival = self.s.arriving.map(|a| a.0);
        let start = line.to_chip.front().filter(|_| arrival.is_none()).map(|b| b.0.max(self.s.last_rx_end));
        let idle = self.s.quiet_since.filter(|_| arrival.is_none()).map(|q| q + self.cycles(sys, IDLE_BITS));
        // A time-out already signalled is no event.
        let now = F4Hub::now(sys);
        let timeout = self.timeout_at(sys).filter(|t| *t > now);
        [arrival, start, idle, timeout].into_iter().flatten().min()
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.sync(sys, now);
        self.update(sys, now);
    }
    fn is_enabled(&self) -> bool {
        self.ready()
    }
    fn reset_model(&mut self, sys: &System) {
        self.s = State::default();
        sys.p.f4.rtl.uart.borrow_mut().baud = 0;
        self.update(sys, F4Hub::now(sys));
    }
}
