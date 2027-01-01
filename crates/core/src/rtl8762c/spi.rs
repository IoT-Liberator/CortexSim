//! SPI: a DesignWare synchronous serial controller (DW; SIBLING) as master
//! in Motorola format, frames of 4 to 16 bits, all four transfer modes,
//! FIFO thresholds and flags, interrupts and DMA requests. The device is
//! the board's `F4Hub::spi_devs[index]`, one exchange per byte, high byte
//! first above 8 bits; without one MISO reads ones.
//!
//! The FIFO depth is UNKNOWN (F6). With `Shared::spi_fifo` unset, holding
//! up to two frames works, and a third, or a flag that depends on the
//! depth, is reported.
//!
//! Reported besides: slave mode, other frame formats, loopback, frames over
//! 16 bits and every control bit Realtek may have added (the RTL8752H has
//! some), configuration changes while enabled, and reading the control
//! register before it is written (its reset value is a build option of the
//! block). The input clock is `StartState::spi_hz`.
//!
//! New code of this repository.

use super::{narrow, Req};
use super::clock;
use crate::f4::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::collections::VecDeque;

const DR: u32 = 0x60;
const DR_END: u32 = 0xF0;

const TXE: u32 = 1;
const TXO: u32 = 1 << 1;
const RXU: u32 = 1 << 2;
const RXO: u32 = 1 << 3;
const RXF: u32 = 1 << 4;

pub struct Spi {
    index: u8,
    base: u32,
    irq: u16,
    ctrl: Option<u32>,
    /// Frames to receive, less one (receive-only and EEPROM modes).
    ndf: u32,
    on: bool,
    ser: u32,
    baud: u32,
    tx_level: u32,
    rx_level: u32,
    imr: u32,
    /// TXO, RXU, RXO.
    latched: u32,
    dma: u32,
    dma_tx: u32,
    dma_rx: u32,
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    /// Frame on the wire, whether its answer is kept, cycle it ends.
    shift: Option<(u16, bool, u64)>,
    /// Frames still to receive without data of our own.
    todo: u32,
    selected: bool,
}

impl Spi {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        Spi {
            index, base, irq,
            ctrl: None, ndf: 0, on: false, ser: 0, baud: 0, tx_level: 0, rx_level: 0,
            imr: 0x3F, latched: 0, dma: 0, dma_tx: 0, dma_rx: 0,
            tx: VecDeque::new(), rx: VecDeque::new(), shift: None, todo: 0, selected: false,
        }
    }

    fn depth(&self, sys: &System) -> Option<usize> {
        sys.p.rtl.spi_fifo.get().map(usize::from)
    }
    fn bits(&self) -> u32 {
        (self.ctrl.unwrap_or(7) & 15) + 1
    }
    fn mode(&self) -> u32 {
        self.ctrl.unwrap_or(0) >> 8 & 3
    }
    fn bad(&self, sys: &System, offset: u32, write: bool) {
        sys.strict_unmodelled(self.base + offset, write);
    }

    fn raw(&self) -> u32 {
        self.latched
            | if self.on && self.tx.len() as u32 <= self.tx_level { TXE } else { 0 }
            | if self.rx.len() as u32 > self.rx_level { RXF } else { 0 }
    }

    fn update(&self, sys: &System) {
        let hub = &sys.p.f4;
        hub.irq_level(sys, self.irq, self.base, self.raw() & self.imr != 0);
        let (tx, rx) = if self.index == 0 { (Req::Spi0Tx, Req::Spi0Rx) } else { (Req::Spi1Tx, Req::Spi1Rx) };
        let n = self.tx.len();
        let room = self.on && self.dma & 2 != 0 && n < self.depth(sys).unwrap_or(2);
        sys.p.rtl.request(sys, tx, room && n as u32 <= self.dma_tx, room);
        let some = self.dma & 1 != 0 && !self.rx.is_empty();
        sys.p.rtl.request(sys, rx, some && self.rx.len() as u32 > self.dma_rx, some);
    }

    fn select(&mut self, sys: &System, on: bool) {
        if self.selected != on {
            self.selected = on;
            let dev = sys.p.f4.spi_devs.borrow()[self.index as usize].clone();
            if let Some(d) = dev {
                d.borrow_mut().select(sys, on);
            }
        }
    }

    /// Put the next frame on the wire if there is one to send or receive.
    fn start(&mut self, sys: &System, at: u64) {
        if self.shift.is_some() || !self.on || self.ser == 0 || self.baud == 0 {
            return;
        }
        let next = if self.todo > 0 {
            self.todo -= 1;
            Some((0, true))
        } else {
            let f = self.tx.pop_front();
            match (self.mode(), f) {
                (_, None) => None,
                (0, Some(f)) => Some((f, true)),
                (1, Some(f)) => Some((f, false)),
                (2, Some(_)) => {
                    // The frame written only triggers the reception.
                    self.todo = self.ndf;
                    Some((0, true))
                }
                (_, Some(f)) => {
                    if self.tx.is_empty() {
                        self.todo = self.ndf + 1;
                    }
                    Some((f, false))
                }
            }
        };
        self.select(sys, next.is_some());
        if let Some((f, keep)) = next {
            let ticks = u64::from(self.baud * self.bits());
            let end = sys.p.f4.clocks.borrow().cycles_for_ticks(clock::SPI, at, ticks);
            self.shift = Some((f, keep, end));
            sys.request_resched();
        }
    }

    fn exchange(&self, sys: &System, f: u16) -> u16 {
        let all = ((1u32 << self.bits()) - 1) as u16;
        let dev = sys.p.f4.spi_devs.borrow()[self.index as usize].clone();
        let Some(dev) = dev else { return all };
        let mut d = dev.borrow_mut();
        let hi = if self.bits() > 8 { u16::from(d.transfer(sys, (f >> 8) as u8)) << 8 } else { 0 };
        (hi | u16::from(d.transfer(sys, f as u8))) & all
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((f, keep, end)) = self.shift.filter(|s| s.2 <= now) {
            self.shift = None;
            let got = self.exchange(sys, f);
            if keep {
                match self.depth(sys) {
                    Some(d) if self.rx.len() >= d => self.latched |= RXO,
                    // Kept or lost: depends on the depth.
                    None if self.rx.len() >= 2 => self.bad(sys, DR, false),
                    _ => self.rx.push_back(got),
                }
            }
            self.start(sys, end);
        }
    }

    fn status(&self, sys: &System) -> u32 {
        // Full or not, for a queue of `n` in a FIFO of unknown depth.
        let full = |n: usize| match self.depth(sys) {
            Some(d) => n >= d,
            None => {
                if n >= 2 {
                    self.bad(sys, 0x28, false);
                }
                n >= 2
            }
        };
        u32::from(self.shift.is_some() || !self.tx.is_empty() && self.ser != 0)
            | u32::from(!full(self.tx.len())) << 1
            | u32::from(self.tx.is_empty()) << 2
            | u32::from(!self.rx.is_empty()) << 3
            | u32::from(full(self.rx.len())) << 4
    }

    fn clear(&mut self, flags: u32) -> u32 {
        let was = self.latched & flags != 0;
        self.latched &= !flags;
        u32::from(was)
    }

    /// A FIFO threshold the depth allows.
    fn level(&self, sys: &System, offset: u32, v: u32, old: u32) -> u32 {
        match self.depth(sys) {
            Some(d) if (v as usize) < d => v,
            Some(_) => old,
            None => {
                if v >= 2 {
                    self.bad(sys, offset, true);
                }
                v
            }
        }
    }
}

impl Peripheral for Spi {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, F4Hub::now(sys));
        let v = match offset {
            0x00 if self.ctrl.is_some() => self.ctrl.unwrap(),
            0x04 => self.ndf,
            0x08 => u32::from(self.on),
            0x10 => self.ser,
            0x14 => self.baud,
            0x18 => self.tx_level,
            0x1C => self.rx_level,
            0x20 => self.tx.len() as u32,
            0x24 => self.rx.len() as u32,
            0x28 => self.status(sys),
            0x2C => self.imr,
            0x30 => self.raw() & self.imr,
            0x34 => self.raw(),
            0x38 => self.clear(TXO),
            0x3C => self.clear(RXO),
            0x40 => self.clear(RXU),
            0x44 => 0, // no other master
            0x48 => self.clear(TXO | RXU | RXO),
            0x4C => self.dma,
            0x50 => self.dma_tx,
            0x54 => self.dma_rx,
            DR..DR_END => match self.rx.pop_front() {
                Some(f) => u32::from(f),
                None => {
                    self.latched |= RXU;
                    0
                }
            },
            _ => {
                self.bad(sys, offset, false);
                0
            }
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        match offset {
            0x00 if !self.on && v & !0x3CF == 0 && v & 15 >= 3 => self.ctrl = Some(v),
            0x04 if !self.on && v <= 0xFFFF => self.ndf = v,
            0x08 if v == 0 => {
                self.on = false;
                self.tx.clear();
                self.rx.clear();
                self.shift = None;
                self.todo = 0;
                self.select(sys, false);
            }
            0x08 if v == 1 && self.ctrl.is_some() => self.on = true,
            0x10 if self.shift.is_none() => self.ser = v,
            0x14 if !self.on && v <= 0xFFFF => self.baud = v & !1,
            0x18 => self.tx_level = self.level(sys, offset, v, self.tx_level),
            0x1C => self.rx_level = self.level(sys, offset, v, self.rx_level),
            0x2C if v < 0x40 => self.imr = v,
            0x4C if v < 4 => self.dma = v,
            0x50 => self.dma_tx = self.level(sys, offset, v, self.dma_tx),
            0x54 => self.dma_rx = self.level(sys, offset, v, self.dma_rx),
            DR..DR_END if self.on => match self.depth(sys) {
                Some(d) if self.tx.len() >= d => self.latched |= TXO,
                None if self.tx.len() >= 2 => self.bad(sys, offset, true),
                _ => self.tx.push_back((v & ((1u32 << self.bits()) - 1)) as u16),
            },
            _ => self.bad(sys, offset, true),
        }
        self.start(sys, now);
        self.update(sys);
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !narrow(sys, self.base + offset, size, (DR..DR_END).contains(&offset)) {
            self.write(sys, offset, v)
        }
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.shift.map(|s| s.2)
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.shift.is_some()
    }
    fn reset_model(&mut self, sys: &System) {
        self.select(sys, false);
        *self = Spi::new(self.index, self.base, self.irq);
        self.update(sys);
    }
}
