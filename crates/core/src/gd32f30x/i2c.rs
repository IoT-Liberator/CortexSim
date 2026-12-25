//! I2C (UM ch. 18) as a 7-bit master: START, repeated START, address,
//! transmission and reception with the data and shift registers modelled
//! separately (RBNE, BTC, SCL stretching), ACKEN/POAP, STOP, AERR, and DMA
//! with DMALST. One bit takes the SCL period of CKCFG; a byte takes nine.
//! Targets attach through `F4Hub::i2c_devs`.
//!
//! Reported when used: 10-bit addresses, slave general call, SMBus, ARP,
//! PEC, disabled stretching, SMBus alert. LOSTARB and BERR come up when a
//! test asks for them (`F4Hub::i2c_strike`, `i2c_hold`). SADDR0/SADDR1 are
//! stored only.

use super::{dma_line, req};
use crate::f4::{Domain, F4Hub, I2cDevice, I2cError};
use crate::peripherals::Peripheral;
use crate::system::System;

const I2CEN: u32 = 1;
const START: u32 = 1 << 8;
const STOP: u32 = 1 << 9;
const ACKEN: u32 = 1 << 10;
const POAP: u32 = 1 << 11;
const SRESET: u32 = 1 << 15;

const SBSEND: u32 = 1;
const ADDSEND: u32 = 1 << 1;
const BTC: u32 = 1 << 2;
const RBNE: u32 = 1 << 6;
const TBE: u32 = 1 << 7;
const BERR: u32 = 1 << 8;
const LOSTARB: u32 = 1 << 9;
const AERR: u32 = 1 << 10;
/// Flags cleared by writing 0.
const ERRORS: u32 = 0xDF00;

const DMAON: u32 = 1 << 11;
const DMALST: u32 = 1 << 12;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    Start,
    Address(u8),
    Send(u8),
    Receive,
    Stop,
}

/// Phase of the transfer as the master sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// No transfer; the bus is free.
    Idle,
    /// START sent (SBSEND), or address sent and ADDSEND not cleared yet.
    Address,
    Transmit,
    Receive,
    /// After a NACK in either direction: only START or STOP follow.
    Ended,
}

pub struct I2c {
    index: u8,
    base: u32,
    irq_ev: u16,
    irq_er: u16,
    ctl0: u32,
    ctl1: u32,
    saddr: [u32; 2],
    ckcfg: u32,
    rt: u32,
    fmp: u32,
    stat: u32,
    phase: Phase,
    /// STAT1.TR.
    tr: bool,
    /// Data register, and a received byte held in the shift register.
    data: Option<u8>,
    held: Option<u8>,
    op: Option<(Op, u64)>,
    target: Option<usize>,
    /// STAT0 was read while SBSEND/ADDSEND was set (first clear step).
    stat0_read: bool,
    /// POAP: acknowledge the byte being received, decided one byte ahead.
    next_ack: bool,
    /// The last received byte was acknowledged: the target goes on sending.
    open: bool,
}

impl I2c {
    pub fn new(index: u8, base: u32, irq_ev: u16, irq_er: u16) -> Self {
        I2c {
            index,
            base,
            irq_ev,
            irq_er,
            ctl0: 0,
            ctl1: 0,
            saddr: [0; 2],
            ckcfg: 0,
            rt: 2,
            fmp: 0,
            stat: 0,
            phase: Phase::Idle,
            tr: false,
            data: None,
            held: None,
            op: None,
            target: None,
            stat0_read: false,
            next_ack: true,
            open: false,
        }
    }

    /// PCLK1 periods per SCL period.
    fn scl(&self) -> u64 {
        let c = (self.ckcfg & 0xFFF) as u64;
        c * match self.ckcfg >> 14 {
            0 | 1 => 2,
            2 => 3,
            _ => 25,
        }
    }

    fn begin(&mut self, sys: &System, op: Op, from: u64) {
        let bits = if matches!(op, Op::Start | Op::Stop) { 1 } else { 9 };
        let c = sys.p.f4.clocks.borrow();
        self.op = Some((op, c.cycles_for_ticks(Domain::Pclk1, from, (self.scl() * bits).max(1))));
        sys.request_resched();
    }

    fn update(&self, sys: &System) {
        let (s, c) = (self.stat, self.ctl1);
        let buf = s & (TBE | RBNE) != 0;
        let ev = c & (1 << 9) != 0 && (s & (SBSEND | ADDSEND | BTC) != 0 || (c & (1 << 10) != 0 && buf));
        sys.p.f4.irq_level(sys, self.irq_ev, self.base, ev);
        sys.p.f4.irq_level(sys, self.irq_er, self.base + 1, c & (1 << 8) != 0 && s & ERRORS != 0);
        let dma = c & DMAON != 0;
        dma_line(sys, req::i2c(self.index, false), dma && s & RBNE != 0);
        dma_line(sys, req::i2c(self.index, true), dma && s & TBE != 0);
    }

    fn with_target<R>(&self, sys: &System, f: impl FnOnce(&mut dyn I2cDevice) -> R) -> Option<R> {
        let d = sys.p.f4.i2c_devs.borrow()[self.index as usize].get(self.target?)?.1.clone();
        let mut d = d.borrow_mut();
        Some(f(&mut *d))
    }

    /// Start the next bus operation, if the bus is free to.
    fn kick(&mut self, sys: &System, at: u64) {
        if self.op.is_some() || self.ctl0 & I2CEN == 0 || self.phase == Phase::Address {
            return;
        }
        if self.phase == Phase::Transmit {
            // A byte already in the data register goes out before a
            // pending START or STOP.
            if let Some(b) = self.data.take() {
                self.stat = self.stat & !BTC | TBE;
                return self.begin(sys, Op::Send(b), at);
            }
        }
        if self.ctl0 & START != 0 {
            if self.phase == Phase::Idle && sys.p.f4.i2c_taken(self.index as usize) {
                return; // START waits for a free bus
            }
            self.begin(sys, Op::Start, at);
        } else if self.ctl0 & STOP != 0 {
            if self.phase == Phase::Idle {
                self.ctl0 &= !STOP;
            } else {
                self.begin(sys, Op::Stop, at);
            }
        } else if self.phase == Phase::Receive && self.held.is_none() {
            self.begin(sys, Op::Receive, at);
        }
    }

    fn received(&mut self, sys: &System) {
        let b = self.with_target(sys, |d| d.read(sys)).unwrap_or(0xFF);
        let ack = if self.ctl0 & POAP != 0 {
            std::mem::replace(&mut self.next_ack, self.ctl0 & ACKEN != 0)
        } else {
            self.ctl0 & ACKEN != 0
        };
        // DMALST: the last item of the DMA transfer is not acknowledged.
        let full = self.stat & RBNE != 0;
        let left = sys.p.f4.gd.dma_left.get()[req::i2c(self.index, false) as usize];
        let last = self.ctl1 & (DMAON | DMALST) == DMAON | DMALST && left == 1 + u32::from(full);
        if full {
            self.held = Some(b);
            self.stat |= BTC;
        } else {
            self.data = Some(b);
            self.stat |= RBNE;
        }
        self.open = ack && !last;
        if !self.open {
            self.phase = Phase::Ended;
        }
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((op, end)) = self.op {
            if now < end {
                break;
            }
            self.op = None;
            if matches!(op, Op::Address(_) | Op::Send(_) | Op::Receive) {
                match sys.p.f4.i2c_error(self.index as usize) {
                    // The transfer goes on after a bus error in master mode.
                    Some(I2cError::Misplaced) => self.stat |= BERR,
                    Some(I2cError::Arbitration) => {
                        // Back to slave mode, without a STOP on the bus.
                        self.off();
                        self.stat = LOSTARB;
                        break;
                    }
                    None => {}
                }
            }
            match op {
                Op::Start => {
                    self.ctl0 &= !START;
                    self.stat = self.stat & !(TBE | BTC) | SBSEND;
                    self.phase = Phase::Address;
                    if self.tr {
                        self.data = None;
                    }
                    self.tr = false;
                    self.stat0_read = false;
                    self.open = false;
                }
                Op::Address(b) => {
                    let read = b & 1 != 0;
                    self.target =
                        sys.p.f4.i2c_devs.borrow()[self.index as usize].iter().position(|(a, _)| *a == b >> 1);
                    if self.with_target(sys, |d| d.start(sys, read)).unwrap_or(false) {
                        self.stat |= ADDSEND;
                        self.tr = !read;
                        self.next_ack = true;
                    } else {
                        self.stat |= AERR;
                        self.phase = Phase::Ended;
                        self.target = None;
                    }
                }
                Op::Send(b) => {
                    if !self.with_target(sys, |d| d.write(sys, b)).unwrap_or(false) {
                        self.stat |= AERR;
                        self.phase = Phase::Ended;
                    } else if self.data.is_none() {
                        self.stat |= BTC;
                    }
                }
                Op::Receive => self.received(sys),
                Op::Stop => {
                    self.ctl0 &= !STOP;
                    if std::mem::take(&mut self.open) {
                        let next = self.with_target(sys, |d| d.read(sys)).unwrap_or(0xFF);
                        sys.p.f4.i2c_overrun(sys, self.index as usize, next);
                    }
                    self.with_target(sys, |d| d.stop(sys));
                    self.target = None;
                    self.phase = Phase::Idle;
                    self.tr = false;
                    self.stat &= !TBE;
                    if self.held.is_none() {
                        self.stat &= !BTC;
                    }
                }
            }
            self.kick(sys, end);
        }
        self.update(sys);
    }

    fn sync(&mut self, sys: &System) -> u64 {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        if self.ctl0 & START != 0 {
            // The bus may have become free.
            self.kick(sys, now);
        }
        now
    }

    fn off(&mut self) {
        self.op = None;
        self.stat = 0;
        self.phase = Phase::Idle;
        self.tr = false;
        (self.data, self.held, self.target) = (None, None, None);
    }
}

impl Peripheral for I2c {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = self.sync(sys);
        let v = match offset {
            0x00 => self.ctl0,
            0x04 => self.ctl1,
            0x08 => self.saddr[0],
            0x0C => self.saddr[1],
            0x10 => {
                let v = if self.tr { 0 } else { self.data.unwrap_or(0) as u32 };
                if !self.tr {
                    // A held byte moves up and the clock is released.
                    self.data = self.held.take();
                    self.stat &= !BTC;
                    if self.data.is_none() {
                        self.stat &= !RBNE;
                    }
                    self.kick(sys, now);
                }
                v
            }
            0x14 => {
                self.stat0_read = true;
                self.stat
            }
            0x18 => {
                let master = self.phase != Phase::Idle;
                let busy = master || sys.p.f4.i2c_taken(self.index as usize);
                let v = u32::from(master) | u32::from(busy) << 1 | u32::from(self.tr) << 2;
                if self.stat0_read && self.stat & ADDSEND != 0 {
                    self.stat &= !ADDSEND;
                    if self.tr {
                        self.phase = Phase::Transmit;
                        self.stat |= TBE;
                    } else {
                        self.phase = Phase::Receive;
                    }
                    self.kick(sys, now);
                }
                v
            }
            0x1C => self.ckcfg,
            0x20 => self.rt,
            0x90 => self.fmp,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = self.sync(sys);
        let report = || sys.strict_unmodelled(self.base + offset, true);
        match offset {
            0x00 => {
                if v & !0x8F01 != 0 {
                    // SMBus, ARP, PEC, general call, no stretching, alert,
                    // reserved bits.
                    report();
                }
                if v & SRESET != 0 {
                    // Held in reset.
                    *self = I2c::new(self.index, self.base, self.irq_ev, self.irq_er);
                    self.ctl0 = SRESET;
                    sys.p.f4.i2c_unstick(self.index as usize);
                } else {
                    self.ctl0 = v & 0x7FFF;
                    if v & I2CEN == 0 {
                        self.off();
                        self.ctl0 &= !(START | STOP);
                    } else if v & START != 0 && (self.ckcfg & 0xFFF == 0 || self.ctl1 & 0x3F < 2) {
                        // No SCL clock configured, or I2CCLK below 2 MHz.
                        report();
                    }
                    self.kick(sys, now);
                }
            }
            0x04 => {
                if v & !0x1F3F != 0 {
                    report();
                }
                self.ctl1 = v & 0x1F3F;
            }
            0x08 => {
                if v & (1 << 15) != 0 {
                    report(); // 10-bit slave address
                }
                self.saddr[0] = v & 0x83FF;
            }
            0x0C => self.saddr[1] = v & 0xFF,
            0x10 => {
                let b = v as u8;
                if self.stat & SBSEND != 0 {
                    if b & 0xF8 == 0xF0 {
                        report(); // 10-bit address header
                    }
                    self.stat &= !SBSEND;
                    self.stat0_read = false;
                    self.begin(sys, Op::Address(b), now);
                } else if self.phase == Phase::Transmit && self.data.is_none() {
                    self.data = Some(b);
                    self.stat &= !(TBE | BTC);
                    self.kick(sys, now);
                } else if self.phase == Phase::Ended && self.tr {
                    // The target refused the previous byte: this one is
                    // never sent.
                    self.data = Some(b);
                    self.stat &= !TBE;
                } else {
                    // Nothing to send, or the waiting byte overwritten.
                    report();
                }
            }
            0x14 => self.stat &= v | !ERRORS,
            0x1C => {
                if v & 0x3000 != 0 || (self.ctl0 & I2CEN != 0 && v != self.ckcfg) {
                    report(); // only to be written with I2CEN clear
                }
                self.ckcfg = v & 0xCFFF;
            }
            0x20 => self.rt = v & 0x7F,
            0x90 => self.fmp = v & 1,
            _ => report(),
        }
        self.update(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.op.map(|o| o.1)
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = I2c::new(self.index, self.base, self.irq_ev, self.irq_er);
        self.update(sys);
    }

    fn is_enabled(&self) -> bool {
        self.op.is_some()
    }
}
