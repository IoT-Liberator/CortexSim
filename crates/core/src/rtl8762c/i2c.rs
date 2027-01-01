//! I2C: a DesignWare controller (DW; SIBLING) as 7-bit master in standard
//! and fast mode. Targets are the board's `F4Hub::i2c_devs[index]`.
//!
//! The block works through a queue of commands (send a byte, receive a
//! byte), each of which can ask for a STOP or a repeated START. When the
//! queue runs empty without a STOP the bus is held. That is how the block
//! behaves when built with the "hold on empty" option; a build without it
//! would send STOP by itself. Which one the chip has is UNKNOWN (F5).
//!
//! A bit lasts high count + 3 and low count + 1 input clocks (INFERRED from
//! the formulas of Linux's `i2c-designware`). The input clock is
//! `StartState::i2c_hz`.
//!
//! The FIFO depth is UNKNOWN (F5); see `spi.rs` for what that means.
//!
//! Reported besides: slave mode, 10-bit addresses, high speed, special
//! addressing, user abort, disabling in the middle of a transfer, the
//! identification words, and reading a configuration register before it is
//! written (reset values are build options of the block). No other master
//! exists, so arbitration is never lost.
//!
//! New code of this repository.

use super::{narrow, Req};
use super::clock;
use crate::f4::F4Hub;
use crate::soc::I2cRef;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::collections::VecDeque;

// Commands in the queue.
const READ: u32 = 1 << 8;
const STOP: u32 = 1 << 9;
const RESTART: u32 = 1 << 10;

// Raw interrupts.
const RX_UNDER: u32 = 1;
const RX_OVER: u32 = 1 << 1;
const RX_FULL: u32 = 1 << 2;
const TX_OVER: u32 = 1 << 3;
const TX_EMPTY: u32 = 1 << 4;
const TX_ABRT: u32 = 1 << 6;
const ACTIVITY: u32 = 1 << 8;
const STOP_DET: u32 = 1 << 9;
const START_DET: u32 = 1 << 10;

const DATA_CMD: u32 = 0x10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    /// START or repeated START, then the address.
    Address { read: bool },
    Send { byte: u8, stop: bool },
    Receive { stop: bool },
    Stop,
}

pub struct I2c {
    index: u8,
    base: u32,
    irq: u16,
    /// Configuration words as written, by register number (offset / 4).
    cfg: [Option<u32>; 0x2A],
    on: bool,
    mask: u32,
    latched: u32,
    source: u32,
    rx_level: u32,
    tx_level: u32,
    dma: u32,
    dma_tx: u32,
    dma_rx: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u8>,
    op: Option<(Op, u64)>,
    /// Direction of the transfer that holds the bus.
    bus: Option<bool>,
    /// The START the next command asks for was sent.
    started: bool,
    dev: Option<I2cRef>,
}

impl I2c {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        I2c {
            index, base, irq,
            cfg: [None; 0x2A], on: false, mask: 0x8FF, latched: 0, source: 0,
            rx_level: 0, tx_level: 0, dma: 0, dma_tx: 0, dma_rx: 0,
            tx: VecDeque::new(), rx: VecDeque::new(), op: None, bus: None, started: false, dev: None,
        }
    }

    fn bad(&self, sys: &System, offset: u32, write: bool) {
        sys.strict_unmodelled(self.base + offset, write);
    }
    fn depth(&self, sys: &System) -> Option<usize> {
        sys.p.rtl.i2c_fifo.get().map(usize::from)
    }
    fn reg(&self, offset: u32) -> Option<u32> {
        self.cfg[offset as usize / 4]
    }
    fn active(&self) -> bool {
        self.op.is_some() || self.bus.is_some()
    }

    /// Input clocks per bit; None if the counts were never written.
    fn bit(&self) -> Option<u64> {
        let (hi, lo) = if self.reg(0)? >> 1 & 3 == 1 { (0x14, 0x18) } else { (0x1C, 0x20) };
        Some(u64::from(self.reg(hi)?) + 3 + u64::from(self.reg(lo)?) + 1)
    }

    fn raw(&self) -> u32 {
        self.latched
            | if self.rx.len() as u32 > self.rx_level { RX_FULL } else { 0 }
            | if self.on && self.tx.len() as u32 <= self.tx_level { TX_EMPTY } else { 0 }
    }

    fn update(&self, sys: &System) {
        let hub = &sys.p.f4;
        hub.irq_level(sys, self.irq, self.base, self.raw() & self.mask != 0);
        let (tx, rx) = if self.index == 0 { (Req::I2c0Tx, Req::I2c0Rx) } else { (Req::I2c1Tx, Req::I2c1Rx) };
        let n = self.tx.len();
        let room = self.on && self.dma & 2 != 0 && self.latched & TX_ABRT == 0 && n < self.depth(sys).unwrap_or(2);
        sys.p.rtl.request(sys, tx, room && n as u32 <= self.dma_tx, room);
        let some = self.dma & 1 != 0 && !self.rx.is_empty();
        sys.p.rtl.request(sys, rx, some && self.rx.len() as u32 > self.dma_rx, some);
    }

    fn begin(&mut self, sys: &System, op: Op, at: u64) {
        let bits = match op {
            Op::Address { .. } => 10,
            Op::Send { .. } | Op::Receive { .. } => 9,
            Op::Stop => 1,
        };
        let ticks = bits * self.bit().unwrap_or(1);
        self.op = Some((op, sys.p.f4.clocks.borrow().cycles_for_ticks(clock::I2C, at, ticks)));
        self.latched |= ACTIVITY | if matches!(op, Op::Address { .. }) { START_DET } else { 0 };
        sys.request_resched();
    }

    /// Take up the next command, if the block can.
    fn start(&mut self, sys: &System, at: u64) {
        if self.op.is_some() || !self.on || self.latched & TX_ABRT != 0 {
            return;
        }
        let Some(&c) = self.tx.front() else { return };
        let read = c & READ != 0;
        let turn = self.bus.is_some_and(|b| b != read);
        if self.bus.is_none() || !self.started && (turn || c & RESTART != 0) {
            if self.bus.is_some() && self.reg(0).unwrap_or(0) & 1 << 5 == 0 {
                self.bad(sys, DATA_CMD, true); // repeated START turned off
                self.tx.clear();
                return;
            }
            self.started = true;
            return self.begin(sys, Op::Address { read }, at);
        }
        self.tx.pop_front();
        self.started = false;
        let stop = c & STOP != 0;
        self.begin(sys, if read { Op::Receive { stop } } else { Op::Send { byte: c as u8, stop } }, at);
    }

    /// No acknowledge: the queue is flushed and stays so until the abort
    /// is cleared; STOP goes out.
    fn abort(&mut self, sys: &System, source: u32, at: u64) {
        self.source |= source;
        self.latched |= TX_ABRT;
        self.tx.clear();
        self.started = false;
        self.begin(sys, Op::Stop, at);
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((op, end)) = self.op.filter(|o| o.1 <= now) {
            self.op = None;
            match op {
                Op::Address { read } => {
                    let addr = (self.reg(4).unwrap_or(0) & 0x7F) as u8;
                    self.dev = sys.p.f4.i2c_devs.borrow()[self.index as usize].iter().find(|d| d.0 == addr).map(|d| d.1.clone());
                    self.bus = Some(read);
                    let ack = self.dev.as_ref().is_some_and(|d| d.borrow_mut().start(sys, read));
                    if !ack {
                        self.dev = None;
                        self.abort(sys, 1, end);
                    }
                }
                Op::Send { byte, stop } => {
                    let ack = self.dev.as_ref().is_some_and(|d| d.borrow_mut().write(sys, byte));
                    if !ack {
                        self.abort(sys, 1 << 3, end);
                    } else if stop {
                        self.begin(sys, Op::Stop, end);
                    }
                }
                Op::Receive { stop } => {
                    let b = self.dev.as_ref().map_or(0xFF, |d| d.borrow_mut().read(sys));
                    match self.depth(sys) {
                        Some(d) if self.rx.len() >= d => self.latched |= RX_OVER,
                        None if self.rx.len() >= 2 => self.bad(sys, DATA_CMD, false),
                        _ => self.rx.push_back(b),
                    }
                    if stop {
                        self.begin(sys, Op::Stop, end);
                    }
                }
                Op::Stop => {
                    if let Some(d) = self.dev.take() {
                        d.borrow_mut().stop(sys);
                    }
                    self.bus = None;
                    self.latched |= STOP_DET;
                }
            }
            self.start(sys, end);
        }
    }

    fn enable(&mut self, sys: &System) {
        // Master, not slave, 7-bit, standard or fast; a target; timing.
        let con = self.reg(0).unwrap_or(0);
        let ok = con & 0x51 == 0x41 && matches!(con >> 1 & 3, 1 | 2) && self.reg(4).is_some() && self.bit().is_some();
        if ok {
            self.on = true;
        } else {
            self.bad(sys, 0x6C, true);
        }
    }

    fn status(&self, sys: &System) -> u32 {
        let full = |n: usize| match self.depth(sys) {
            Some(d) => n >= d,
            None => {
                if n >= 2 {
                    self.bad(sys, 0x70, false);
                }
                n >= 2
            }
        };
        u32::from(self.active()) * 0x21
            | u32::from(!full(self.tx.len())) << 1
            | u32::from(self.tx.is_empty()) << 2
            | u32::from(!self.rx.is_empty()) << 3
            | u32::from(full(self.rx.len())) << 4
    }

    fn clear(&mut self, flags: u32) -> u32 {
        let was = self.latched & flags != 0;
        self.latched &= !flags;
        if flags & TX_ABRT != 0 {
            self.source = 0;
        }
        u32::from(was)
    }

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

impl Peripheral for I2c {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        let v = match offset {
            DATA_CMD => self.rx.pop_front().map_or_else(
                || {
                    self.latched |= RX_UNDER;
                    0
                },
                u32::from,
            ),
            0x00..=0x28 | 0x7C | 0x94 | 0xA0 if self.reg(offset).is_some() => self.reg(offset).unwrap(),
            0x2C => self.raw() & self.mask,
            0x30 => self.mask,
            0x34 => self.raw(),
            0x38 => self.rx_level,
            0x3C => self.tx_level,
            0x40 => self.clear(RX_UNDER | RX_OVER | TX_OVER | TX_ABRT | STOP_DET | START_DET | if self.active() { 0 } else { ACTIVITY }),
            0x44 => self.clear(RX_UNDER),
            0x48 => self.clear(RX_OVER),
            0x4C => self.clear(TX_OVER),
            0x50 | 0x58 | 0x68 => 0, // slave events never come
            0x54 => self.clear(TX_ABRT),
            0x5C => self.clear(if self.active() { 0 } else { ACTIVITY }),
            0x60 => self.clear(STOP_DET),
            0x64 => self.clear(START_DET),
            0x6C | 0x9C => u32::from(self.on),
            0x70 => self.status(sys),
            0x74 => self.tx.len() as u32,
            0x78 => self.rx.len() as u32,
            0x80 => self.source,
            0x88 => self.dma,
            0x8C => self.dma_tx,
            0x90 => self.dma_rx,
            _ => {
                self.bad(sys, offset, false);
                0
            }
        };
        self.start(sys, now);
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        match offset {
            DATA_CMD if self.on && v < 0x800 => {
                if self.latched & TX_ABRT == 0 {
                    match self.depth(sys) {
                        Some(d) if self.tx.len() >= d => self.latched |= TX_OVER,
                        None if self.tx.len() >= 2 => self.bad(sys, offset, true),
                        _ => self.tx.push_back(v),
                    }
                }
            }
            0x00 if !self.on && v < 0x80 => self.cfg[0] = Some(v),
            0x04 if !self.on && v < 0x80 => self.cfg[1] = Some(v),
            0x08 | 0x14..=0x20 | 0xA0 if !self.on && v <= 0xFFFF => self.cfg[offset as usize / 4] = Some(v),
            0x7C | 0x94 if !self.on => self.cfg[offset as usize / 4] = Some(v),
            0x30 if v < 0x1000 => self.mask = v,
            0x38 => self.rx_level = self.level(sys, offset, v, self.rx_level),
            0x3C => self.tx_level = self.level(sys, offset, v, self.tx_level),
            0x6C if v == 1 && !self.on => self.enable(sys),
            0x6C if v == 1 => {}
            0x6C if v == 0 && !self.active() => {
                self.on = false;
                self.started = false;
                self.tx.clear();
                self.rx.clear();
            }
            0x88 if v < 4 => self.dma = v,
            0x8C => self.dma_tx = self.level(sys, offset, v, self.dma_tx),
            0x90 => self.dma_rx = self.level(sys, offset, v, self.dma_rx),
            _ => self.bad(sys, offset, true),
        }
        self.start(sys, now);
        self.update(sys);
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !narrow(sys, self.base + offset, size, offset == DATA_CMD) {
            self.write(sys, offset, v)
        }
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.op.map(|o| o.1)
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.active()
    }
    fn reset_model(&mut self, sys: &System) {
        if let Some(d) = self.dev.take() {
            d.borrow_mut().stop(sys);
        }
        *self = I2c::new(self.index, self.base, self.irq);
        self.update(sys);
    }
}
