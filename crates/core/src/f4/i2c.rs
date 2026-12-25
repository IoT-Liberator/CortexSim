//! I2C controller of the STM32F1/F2/F4 layout (RM0402 §24.6), master mode:
//! START/repeated START, 7-bit addressing, transmit and receive with
//! ACK/NACK, POS, BTF clock stretching, STOP, AF on NACK. Bus timing comes
//! from CCR and the APB1 clock (9 SCL periods per byte). Targets attach
//! through [`super::I2cDevice`]. DMA requests (DMAEN) with the automatic
//! NACK of the last byte (LAST) are modelled. Slave mode, 10-bit addressing,
//! SMBus and PEC are not: enabling them is reported. A test can hold SDA,
//! keep the bus busy, or make a byte lose arbitration or end in a bus error
//! ([`super::I2cFault`]).

use super::dma::Request;
use super::{Domain, F4Hub, I2cError};
use crate::peripherals::Peripheral;
use crate::system::System;

const SB: u32 = 1;
const ADDR: u32 = 1 << 1;
const BTF: u32 = 1 << 2;
const RXNE: u32 = 1 << 6;
const TXE: u32 = 1 << 7;
const BERR: u32 = 1 << 8;
const ARLO: u32 = 1 << 9;
const AF: u32 = 1 << 10;
const OVR: u32 = 1 << 11;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    /// START (or repeated START) condition in progress.
    Start,
    /// Address byte shifting.
    Addr { byte: u8 },
    /// Data byte shifting out.
    Tx { byte: u8 },
    /// Data byte shifting in.
    Rx,
    /// STOP condition in progress.
    Stop,
}

pub struct I2c {
    pub index: u8,
    base: u32,
    irq_ev: u16,
    irq_er: u16,
    cr1: u32,
    cr2: u32,
    oar1: u32,
    oar2: u32,
    ccr: u32,
    trise: u32,
    fltr: u32,
    sr1: u32,
    msl: bool,
    busy: bool,
    tra: bool,
    dr: Option<u8>,
    /// Receiver: a second byte waiting in the shift register (BTF).
    shift: Option<u8>,
    /// POS set: whether the byte coming in now is NACKed, as ACK stood when
    /// the byte before it ended. The first byte of a read has none before
    /// it and is acknowledged.
    pos_nack: bool,
    /// Operation on the bus and the cycle it ends.
    op: Option<(Op, u64)>,
    /// Target addressed by the current transfer.
    target: Option<usize>,
    /// SR1 was read with ADDR set (ADDR clears on the following SR2 read).
    addr_sr1_read: bool,
    /// SR1 was read with SB set (SB clears on the following DR write).
    sb_sr1_read: bool,
    /// SR1 was read with AF/BTF set.
    btf_sr1_read: bool,
    /// Receiver: waiting for ADDR to clear before the first byte.
    rx_after_addr: bool,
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
            cr1: 0,
            cr2: 0,
            oar1: 0,
            oar2: 0,
            ccr: 0,
            trise: 2,
            fltr: 0,
            sr1: 0,
            msl: false,
            busy: false,
            tra: false,
            dr: None,
            shift: None,
            pos_nack: false,
            op: None,
            target: None,
            addr_sr1_read: false,
            sb_sr1_read: false,
            btf_sr1_read: false,
            rx_after_addr: false,
            open: false,
        }
    }

    fn slot(&self) -> usize {
        self.index as usize
    }

    /// APB1 ticks per SCL period.
    fn scl_ticks(&self) -> u64 {
        let c = (self.ccr & 0xFFF).max(1) as u64;
        if self.ccr & (1 << 15) == 0 {
            2 * c
        } else if self.ccr & (1 << 14) == 0 {
            3 * c
        } else {
            25 * c
        }
    }

    fn after(&self, sys: &System, now: u64, scl_periods: u64) -> u64 {
        let ticks = self.scl_ticks() * scl_periods;
        sys.p.f4.clocks.borrow().cycles_for_ticks(Domain::Pclk1, now, ticks.max(1))
    }

    fn update_irq(&self, sys: &System) {
        let ev = self.cr2 & (1 << 9) != 0
            && (self.sr1 & (SB | ADDR | BTF | (1 << 4)) != 0
                || (self.cr2 & (1 << 10) != 0 && self.sr1 & (TXE | RXNE) != 0));
        let er = self.cr2 & (1 << 8) != 0 && self.sr1 & 0xDF00 != 0;
        sys.p.f4.irq_level(sys, self.irq_ev, self.base, ev);
        sys.p.f4.irq_level(sys, self.irq_er, self.base + 1, er);
        if let (Some(rx), Some(tx)) = (Request::i2c(self.index, false), Request::i2c(self.index, true)) {
            let on = self.cr2 & (1 << 11) != 0;
            sys.p.f4.dma_request(sys, rx, on && self.sr1 & RXNE != 0);
            sys.p.f4.dma_request(sys, tx, on && self.tra && self.sr1 & TXE != 0 && self.sr1 & (SB | ADDR | AF) == 0);
        }
    }

    fn dev(&self, sys: &System, f: impl FnOnce(&mut dyn super::I2cDevice) -> u32) -> Option<u32> {
        let i = self.target?;
        let devs = sys.p.f4.i2c_devs.borrow();
        let d = devs[self.slot()].get(i)?.1.clone();
        drop(devs);
        let mut d = d.borrow_mut();
        Some(f(&mut *d))
    }

    /// Begin the next bus operation if one is due and none is in progress.
    fn kick(&mut self, sys: &System, now: u64) {
        if self.op.is_some() || self.cr1 & 1 == 0 {
            return;
        }
        // Pending START has priority once the current byte is done.
        if self.cr1 & (1 << 8) != 0 && self.sr1 & SB == 0 && !(self.msl && self.sr1 & ADDR != 0) {
            if !self.msl && sys.p.f4.i2c_taken(self.slot()) {
                // START waits for a free bus.
                return;
            }
            self.op = Some((Op::Start, self.after(sys, now, 1)));
            return;
        }
        if self.cr1 & (1 << 9) != 0 && self.msl && self.sr1 & ADDR == 0 {
            // STOP after the current byte (none in flight here).
            self.op = Some((Op::Stop, self.after(sys, now, 1)));
            return;
        }
        if !self.msl || self.sr1 & (SB | ADDR) != 0 {
            return;
        }
        if self.tra {
            if let Some(b) = self.dr.take() {
                self.sr1 |= TXE;
                self.sr1 &= !BTF;
                self.op = Some((Op::Tx { byte: b }, self.after(sys, now, 9)));
            }
        } else if !self.rx_after_addr && self.sr1 & BTF == 0 {
            // Receive the next byte unless the receiver is stretched (DR
            // and shift register both full) or a NACKed byte ended the read.
            self.op = Some((Op::Rx, self.after(sys, now, 9)));
        }
    }

    /// Complete operations due at or before `now`.
    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((op, end)) = self.op {
            if now < end {
                break;
            }
            self.op = None;
            if matches!(op, Op::Addr { .. } | Op::Tx { .. } | Op::Rx) {
                match sys.p.f4.i2c_error(self.slot()) {
                    // The transfer goes on after a bus error in master mode.
                    Some(I2cError::Misplaced) => self.sr1 |= BERR,
                    Some(I2cError::Arbitration) => {
                        // Back to slave mode, without a STOP on the bus.
                        self.sr1 = self.sr1 & !(TXE | BTF) | ARLO;
                        (self.msl, self.busy, self.tra) = (false, false, false);
                        (self.dr, self.target) = (None, None);
                        break;
                    }
                    None => {}
                }
            }
            match op {
                Op::Start => {
                    self.cr1 &= !(1 << 8);
                    self.sr1 |= SB;
                    self.open = false;
                    self.sr1 &= !(TXE | BTF);
                    self.msl = true;
                    self.busy = true;
                    // A received byte nobody read yet stays in DR.
                    if self.sr1 & RXNE == 0 {
                        self.dr = None;
                    }
                }
                Op::Addr { byte } => {
                    let read = byte & 1 != 0;
                    let addr7 = byte >> 1;
                    let devs = sys.p.f4.i2c_devs.borrow();
                    let idx = devs[self.slot()].iter().position(|(a, _)| *a == addr7);
                    drop(devs);
                    self.target = idx;
                    let ack = self.dev(sys, |d| d.start(sys, read) as u32).unwrap_or(0) != 0;
                    if ack {
                        self.sr1 |= ADDR;
                        self.tra = !read;
                        self.rx_after_addr = read;
                        self.pos_nack = false;
                    } else {
                        self.sr1 |= AF;
                        self.target = None;
                    }
                }
                Op::Tx { byte } => {
                    let ack = self.dev(sys, |d| d.write(sys, byte) as u32).unwrap_or(0) != 0;
                    if !ack {
                        self.sr1 |= AF;
                    } else if self.dr.is_none() {
                        self.sr1 |= BTF;
                    }
                }
                Op::Rx => {
                    let b = self.dev(sys, |d| d.read(sys) as u32).unwrap_or(0xFF) as u8;
                    // LAST: the byte after the DMA's next-to-last item is
                    // NACKed by hardware (RM0402 §24.3.7).
                    let last = self.cr2 & (3 << 11) == 3 << 11
                        && Request::i2c(self.index, false).is_some_and(|r| sys.p.f4.sig.dma_ending.get() & (1 << r as u8) != 0);
                    // ACK governs the byte in the shift register, or with
                    // POS the one after it (RM0402 §24.6.1).
                    let no_ack = self.cr1 & (1 << 10) == 0;
                    let nack = last || if self.cr1 & (1 << 11) != 0 { self.pos_nack } else { no_ack };
                    self.pos_nack = no_ack;
                    self.open = !nack;
                    if self.sr1 & RXNE != 0 {
                        // DR still full: the byte waits in the shift
                        // register and the clock is stretched (BTF).
                        self.sr1 |= BTF;
                        self.shift = Some(b);
                    } else {
                        self.dr = Some(b);
                        self.sr1 |= RXNE;
                    }
                    if nack {
                        // After a NACK the target releases the bus; only a
                        // STOP or repeated START follows.
                        self.rx_after_addr = true;
                    }
                }
                Op::Stop => {
                    self.cr1 &= !(1 << 9);
                    if std::mem::take(&mut self.open) {
                        let next = self.dev(sys, |d| d.read(sys) as u32).unwrap_or(0xFF) as u8;
                        sys.p.f4.i2c_overrun(sys, self.slot(), next);
                    }
                    self.dev(sys, |d| {
                        d.stop(sys);
                        0
                    });
                    self.target = None;
                    self.msl = false;
                    self.busy = false;
                    self.tra = false;
                    self.sr1 &= !(TXE | BTF);
                    self.rx_after_addr = false;
                }
            }
            self.kick(sys, end);
        }
        self.update_irq(sys);
    }

    fn sync(&mut self, sys: &System) -> u64 {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        if self.cr1 & (1 << 8) != 0 {
            // The bus may have become free.
            self.kick(sys, now);
        }
        now
    }
}

impl Peripheral for I2c {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.cr1),
            0x04 => Some(self.cr2),
            0x08 => Some(self.oar1),
            0x0C => Some(self.oar2),
            0x1C => Some(self.ccr),
            0x20 => Some(self.trise),
            0x24 => Some(self.fltr),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = self.sync(sys);
        let v = match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => self.oar1,
            0x0C => self.oar2,
            0x10 => {
                // Reading DR clears RXNE; a byte waiting in the shift
                // register (BTF) moves into DR.
                if self.sr1 & RXNE == 0 {
                    // Nothing received: DR holds no defined value.
                    0
                } else {
                    let v = self.dr.take().unwrap_or(0) as u32;
                    if let Some(b) = self.shift.take() {
                        self.dr = Some(b);
                        self.sr1 &= !BTF;
                    } else {
                        self.sr1 &= !RXNE;
                    }
                    self.kick(sys, now);
                    v
                }
            }
            0x14 => {
                if self.sr1 & ADDR != 0 {
                    self.addr_sr1_read = true;
                }
                if self.sr1 & SB != 0 {
                    self.sb_sr1_read = true;
                }
                if self.sr1 & BTF != 0 {
                    self.btf_sr1_read = true;
                }
                self.sr1
            }
            0x18 => {
                let v = u32::from(self.msl) | u32::from(self.busy || sys.p.f4.i2c_taken(self.slot())) << 1 | u32::from(self.tra) << 2;
                if self.addr_sr1_read && self.sr1 & ADDR != 0 {
                    self.sr1 &= !ADDR;
                    self.addr_sr1_read = false;
                    if self.tra {
                        self.sr1 |= TXE;
                    } else {
                        self.rx_after_addr = false;
                    }
                    self.kick(sys, now);
                }
                v
            }
            0x1C => self.ccr,
            0x20 => self.trise,
            0x24 => self.fltr,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        };
        self.update_irq(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = self.sync(sys);
        match offset {
            0x00 => {
                if v & (1 << 15) != 0 {
                    // SWRST: the peripheral is held in reset.
                    let keep = (self.index, self.base, self.irq_ev, self.irq_er);
                    *self = I2c::new(keep.0, keep.1, keep.2, keep.3);
                    sys.p.f4.i2c_unstick(self.slot());
                    self.cr1 = v & (1 << 15);
                    self.update_irq(sys);
                    return;
                }
                if v & 0x00FA != 0 {
                    // SMBus, ARP, PEC, general call, no-stretch.
                    sys.strict_unmodelled(self.base + offset, true);
                }
                let was_pe = self.cr1 & 1 != 0;
                self.cr1 = v & 0xBFFF;
                if was_pe && v & 1 == 0 {
                    self.op = None;
                    self.sr1 = 0;
                    self.msl = false;
                    self.busy = false;
                    self.tra = false;
                    self.dr = None;
                    self.shift = None;
                }
                if v & (1 << 9) != 0 && self.tra && self.sr1 & BTF != 0 {
                    // STOP after the last byte transmitted.
                    self.sr1 &= !BTF;
                }
                if v & ((1 << 8) | (1 << 9)) != 0 {
                    sys.request_resched();
                }
                self.kick(sys, now);
            }
            0x04 => {
                self.cr2 = v & 0x1F3F;
            }
            0x08 => self.oar1 = v & 0xC3FF,
            0x0C => self.oar2 = v & 0xFF,
            0x10 => {
                let b = (v & 0xFF) as u8;
                // A write to DR clears RXNE and BTF too: a byte received
                // but never read is gone.
                if self.sr1 & RXNE != 0 {
                    self.sr1 &= !(RXNE | BTF);
                    self.dr = None;
                    self.shift = None;
                }
                if self.sr1 & SB != 0 {
                    // Address phase.
                    self.sr1 &= !SB;
                    self.sb_sr1_read = false;
                    self.op = Some((Op::Addr { byte: b }, self.after(sys, now, 9)));
                    sys.request_resched();
                } else if self.msl && self.tra {
                    if self.dr.is_some() {
                        sys.strict_unmodelled(self.base + offset, true);
                    }
                    self.dr = Some(b);
                    self.sr1 &= !(TXE | BTF);
                    self.kick(sys, now);
                    sys.request_resched();
                } else {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x14 => {
                // rc_w0 error flags.
                self.sr1 &= v | !0xDF00;
            }
            0x1C => self.ccr = v & 0xCFFF,
            0x20 => self.trise = v & 0x3F,
            0x24 => self.fltr = v & 0x1F,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        let _ = OVR;
        self.update_irq(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.op.map(|o| o.1)
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }

    fn shift_time(&mut self, cycles: u64) {
        self.op = self.op.map(|(o, t)| (o, t + cycles));
    }

    fn reset_model(&mut self, sys: &System) {
        *self = I2c::new(self.index, self.base, self.irq_ev, self.irq_er);
        self.update_irq(sys);
    }
}
