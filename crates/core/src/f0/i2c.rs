//! STM32F0 I2C (RM0360 §22), seven-bit controller and target transfers:
//! NBYTES, RELOAD, AUTOEND, the software end with TC and restart, NACK
//! with the automatic STOP, clock stretching while software is late,
//! interrupts and DMA. SCL runs from TIMINGR and the kernel clock (I2C1:
//! HSI or SYSCLK, I2C2: PCLK), plus the synchronisation delay.
//!
//! Targets are the board's devices (`Soc::i2c_devs`, 7-bit addresses);
//! an address nobody answers is a NACK. An independent peer can address this
//! peripheral through I2C injection, using OA1 or masked OA2 and stretching.
//! Reported: 10-bit addresses, no-stretch and byte-control modes, general
//! call and SMBus. The ideal bus has no contention or line errors.

mod target;
use target::{Target, ADDR, NACK};

use super::{cycle_of, now_ps, ps_at, Req, PS};
use crate::soc::I2cRef;
use crate::peripherals::Peripheral;
use crate::system::System;

const TXE: u32 = 1;
const TXIS: u32 = 1 << 1;
const RXNE: u32 = 1 << 2;
const NACKF: u32 = 1 << 4;
const STOPF: u32 = 1 << 5;
const TC: u32 = 1 << 6;
const TCR: u32 = 1 << 7;
const BUSY: u32 = 1 << 15;

const RD: u32 = 1 << 10;
const START: u32 = 1 << 13;
const STOP: u32 = 1 << 14;
const RELOAD: u32 = 1 << 24;
const AUTOEND: u32 = 1 << 25;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Phase {
    Idle,
    Target(Target),
    /// START and the address byte are on the bus.
    Address,
    /// A data byte is on the bus (written byte, or a read).
    Data(u8),
    /// SCL held low: waiting for TXDR, RXDR, CR2 or a STOP request.
    Stretch,
    Stop,
}

impl Phase {
    // Stretch is released by firmware. The peer clocks target operations.
    fn controller_clocked(self) -> bool {
        matches!(self, Self::Address | Self::Data(_) | Self::Stop)
    }
}

pub struct I2c {
    index: u8,
    base: u32,
    irq: u16,
    cr1: u32,
    cr2: u32,
    oar: [u32; 2],
    timingr: u32,
    isr: u32,
    rxdr: u32,
    txdr: Option<u8>,
    phase: Phase,
    ends: u128,
    /// Bytes left of NBYTES.
    left: u32,
    dev: Option<I2cRef>,
    /// Bytes received while RXDR was full wait in the shift register.
    held: Option<u8>,
}

impl I2c {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        I2c {
            index, base, irq,
            cr1: 0, cr2: 0, oar: [0; 2], timingr: 0,
            isr: TXE,
            rxdr: 0, txdr: None,
            phase: Phase::Idle, ends: 0, left: 0, dev: None, held: None,
        }
    }

    fn scl_ps(&self, sys: &System) -> u128 {
        let hz = if self.index == 1 { sys.p.f0.i2c1_hz.get() } else { super::clocks(sys).pclk1 }.max(1) as u128;
        let t = self.timingr;
        let presc = (t >> 28) as u128 + 1;
        let counts = (t & 0xFF) as u128 + 1 + (t >> 8 & 0xFF) as u128 + 1;
        // tSYNC1 + tSYNC2: two to three kernel clocks each plus the digital
        // filter (§22.4.9); four in total here, slopes and analog filter
        // left out.
        let sync = 4 + 2 * (self.cr1 >> 8 & 15) as u128;
        (counts * presc + sync) * PS / hz
    }

    fn update(&self, sys: &System) {
        let e = |f: u32, b: u32| self.isr & f != 0 && self.cr1 & 1 << b != 0;
        let l = e(TXIS, 1) || e(RXNE, 2) || e(ADDR, 3) || e(NACKF, 4) || e(STOPF, 5) || e(TC | TCR, 6);
        sys.p.soc.irq_level(sys, self.irq, self.base, l);
        let (tx, rx) = if self.index == 1 { (Req::I2c1Tx, Req::I2c1Rx) } else { (Req::I2c2Tx, Req::I2c2Rx) };
        sys.p.f0.dma_level(sys, tx, e(TXIS, 14));
        sys.p.f0.dma_level(sys, rx, e(RXNE, 15));
    }

    fn go(&mut self, sys: &System, p: Phase, at: u128, bits: u32) {
        self.phase = p;
        self.ends = at + self.scl_ps(sys) * bits as u128;
        sys.request_resched();
    }

    fn stop(&mut self, sys: &System, at: u128) {
        self.cr2 &= !STOP;
        self.isr &= !(TC | TCR | TXIS);
        self.go(sys, Phase::Stop, at, 1);
    }

    /// The bus is held at a byte boundary at `at`: do what can be done.
    fn proceed(&mut self, sys: &System, at: u128) {
        self.phase = Phase::Stretch;
        if self.cr2 & STOP != 0 {
            return self.stop(sys, at);
        }
        if self.left == 0 {
            if self.cr2 & RELOAD != 0 {
                self.isr |= TCR;
            } else if self.cr2 & AUTOEND != 0 {
                self.stop(sys, at);
            } else {
                self.isr |= TC;
            }
            return;
        }
        if self.cr2 & RD != 0 {
            // The next byte moves only once RXDR is free.
            if self.held.is_none() {
                self.go(sys, Phase::Data(0), at, 9);
            }
        } else if let Some(b) = self.txdr.take() {
            self.isr |= TXE;
            self.isr &= !TXIS;
            self.go(sys, Phase::Data(b), at, 9);
        } else {
            self.isr |= TXIS | TXE;
        }
    }

    fn nack(&mut self, sys: &System, at: u128) {
        self.isr |= NACKF;
        // Data waiting in TXDR stays until the flush (§22.4.8).
        self.stop(sys, at);
    }

    fn advance(&mut self, sys: &System, now: u128) {
        while self.phase.controller_clocked() && self.ends <= now {
            let at = self.ends;
            match self.phase {
                Phase::Address => {
                    self.cr2 &= !START;
                    let a = (self.cr2 >> 1 & 0x7F) as u8;
                    let read = self.cr2 & RD != 0;
                    let dev = sys.p.soc.i2c_devs.borrow()[self.index as usize].iter().find(|d| d.0 == a).map(|d| d.1.clone());
                    let ack = dev.as_ref().is_some_and(|d| d.borrow_mut().start(sys, read));
                    self.dev = dev;
                    if ack {
                        self.proceed(sys, at);
                    } else {
                        self.nack(sys, at);
                    }
                }
                Phase::Data(b) => {
                    self.left -= 1;
                    let dev = self.dev.clone();
                    if self.cr2 & RD != 0 {
                        let v = dev.map_or(0xFF, |d| d.borrow_mut().read(sys));
                        if self.isr & RXNE != 0 {
                            self.held = Some(v);
                        } else {
                            self.rxdr = v as u32;
                            self.isr |= RXNE;
                        }
                        self.proceed(sys, at);
                    } else if dev.is_some_and(|d| d.borrow_mut().write(sys, b)) {
                        self.proceed(sys, at);
                    } else {
                        self.nack(sys, at);
                    }
                }
                _ => {
                    if let Some(d) = self.dev.take() {
                        d.borrow_mut().stop(sys);
                    }
                    self.cr2 &= !NACK;
                    self.isr = self.isr & !BUSY | STOPF;
                    self.phase = Phase::Idle;
                }
            }
        }
    }
}

impl Peripheral for I2c {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = now_ps(sys);
        self.advance(sys, now);
        let v = match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 | 0x0C => self.oar[(offset as usize - 8) / 4],
            0x10 => self.timingr,
            0x18 => self.isr,
            0x1C => 0,
            0x24 => {
                let v = self.rxdr;
                self.isr &= !RXNE;
                if let Some(h) = self.held.take() {
                    self.rxdr = h as u32;
                    self.isr |= RXNE;
                    if self.phase == Phase::Stretch {
                        self.proceed(sys, now);
                    }
                }
                v
            }
            0x28 => self.txdr.unwrap_or(0) as u32,
            0x14 | 0x20 if self.index == 1 => 0,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = now_ps(sys);
        self.advance(sys, now);
        let bad = |c: bool| {
            if c {
                sys.strict_unmodelled(self.base + offset, true);
            }
        };
        let on = self.cr1 & 1 != 0;
        match offset {
            0x00 => {
                // SMBus, general call, no stretching, byte control.
                bad(v & 0x00FF_0000 != 0);
                bad(on && v & 1 != 0 && (v ^ self.cr1) & 0x1F00 != 0);
                self.cr1 = v & 0x00FF_DFFF;
                if v & 1 == 0 {
                    // Software reset (§22.4.6): lines released, flags reset.
                    self.isr = TXE;
                    self.cr2 &= !(START | STOP | NACK);
                    self.phase = Phase::Idle;
                    self.txdr = None;
                    self.held = None;
                    self.dev = None;
                }
            }
            0x04 => {
                bad(v & (1 << 11 | 1 << 26) != 0);
                bad(self.cr2 & START != 0 && (v ^ self.cr2) & 0x00FF_07FF != 0);
                bad(!on && v & (START | STOP) != 0);
                // The peer interface does not model competing controllers.
                if matches!(self.phase, Phase::Target(_)) && v & (START | STOP) != 0 {
                    bad(true);
                    return;
                }
                let old = self.cr2;
                self.cr2 = v & 0x03FF_FFFF | old & (START | STOP | NACK);
                if !on {
                    self.cr2 &= !(START | STOP | NACK);
                    return;
                }
                let nbytes = v >> 16 & 0xFF;
                if v & START != 0 && old & START == 0 {
                    match self.phase {
                        Phase::Idle => {
                            self.isr |= BUSY;
                            self.left = nbytes;
                            self.go(sys, Phase::Address, now, 10);
                        }
                        // Restart after TC.
                        Phase::Stretch if self.isr & TC != 0 => {
                            self.isr &= !TC;
                            self.left = nbytes;
                            self.go(sys, Phase::Address, now, 10);
                        }
                        _ => bad(true),
                    }
                } else if v & STOP != 0 && self.phase == Phase::Stretch {
                    self.stop(sys, now);
                } else if self.isr & TCR != 0 && nbytes != 0 {
                    // A new NBYTES continues a reloaded transfer.
                    self.isr &= !TCR;
                    self.left = nbytes;
                    self.proceed(sys, now);
                }
            }
            0x08 | 0x0C => self.write_own_address(sys, offset, v),
            0x10 => {
                bad(on);
                if !on {
                    self.timingr = v & 0xF0FF_FFFF;
                }
            }
            0x14 if self.index == 1 => bad(v & 0x8000_8000 != 0),
            0x18 => {
                // Only TXE can be written, to flush TXDR.
                if v & TXE != 0 {
                    self.txdr = None;
                    self.isr |= TXE;
                    if matches!(self.phase, Phase::Target(Target::Transmit | Target::Sent)) {
                        self.isr |= TXIS;
                    }
                }
            }
            0x1C => {
                if v & ADDR != 0 {
                    self.cr2 &= !START;
                    self.clear_address();
                }
                self.isr &= !(v & (NACKF | STOPF));
            }
            0x28 => {
                bad(self.isr & TXE == 0);
                self.txdr = Some(v as u8);
                self.isr &= !(TXE | TXIS);
                if self.phase == Phase::Stretch && self.cr2 & RD == 0 && self.left != 0 {
                    self.proceed(sys, now);
                }
            }
            _ => bad(true),
        }
        self.update(sys);
        sys.request_resched();
    }

    fn i2c_slave_start(&mut self, sys: &System, addr: u16, read: bool) -> bool {
        self.target_start(sys, addr, read)
    }
    fn i2c_slave_write(&mut self, sys: &System, byte: u8) -> bool {
        self.target_write(sys, byte)
    }
    fn i2c_slave_read(&mut self, sys: &System) -> Option<u8> {
        self.target_read(sys)
    }
    fn i2c_slave_stop(&mut self, sys: &System) -> bool {
        self.target_stop(sys)
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        self.phase.controller_clocked().then(|| cycle_of(sys, self.ends))
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, ps_at(sys, now));
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.phase != Phase::Idle
    }
    fn reset_model(&mut self, sys: &System) {
        *self = I2c::new(self.index, self.base, self.irq);
        self.update(sys);
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;
    use crate::soc::I2cDevice;
    use crate::mcu::Mcu;
    use std::cell::RefCell;
    use std::rc::Rc;

    const I: u32 = 0x4000_5400;

    /// Logs the bus; ACKs `acks` written bytes, reads back 0xA0, 0xA1...
    struct Dev {
        log: Vec<String>,
        acks: u32,
        n: u8,
    }
    impl I2cDevice for Dev {
        fn start(&mut self, _s: &dyn crate::soc::Context, read: bool) -> bool {
            self.log.push(if read { "SR" } else { "SW" }.into());
            true
        }
        fn write(&mut self, _s: &dyn crate::soc::Context, b: u8) -> bool {
            self.log.push(format!("{b:02x}"));
            self.acks -= 1;
            self.acks > 0
        }
        fn read(&mut self, _s: &dyn crate::soc::Context) -> u8 {
            self.n += 1;
            0x9F + self.n
        }
        fn stop(&mut self, _s: &dyn crate::soc::Context) {
            self.log.push("P".into());
        }
    }

    fn setup(acks: u32) -> (Mcu, Rc<RefCell<Dev>>) {
        let m = clocked();
        let d = Rc::new(RefCell::new(Dev { log: vec![], acks, n: 0 }));
        m.sys.p.soc.i2c_devs.borrow_mut()[1].push((0x50, d.clone()));
        w(&m, I + 0x10, 0x1042_0F13); // 100 kHz at 8 MHz
        w(&m, I, 1);
        (m, d)
    }

    #[test]
    fn write_restart_read_with_autoend() {
        let (mut m, d) = setup(9);
        w(&m, I + 4, 0xA0 | 1 << 16 | 1 << 13);
        assert_eq!(r(&m, I + 0x18), 1 << 15 | 1);
        // (20 + 16) x 2 + 4 = 76 cycles per bit, START and 9 bits.
        run(&mut m, 759);
        assert_eq!(r(&m, I + 0x18) & 2, 0);
        run(&mut m, 2);
        assert_eq!(r(&m, I + 0x18) & 3, 3, "TXIS");
        w(&m, I + 0x28, 0x12);
        run(&mut m, 700);
        assert_eq!(r(&m, I + 0x18) & 0x40, 0x40, "TC");
        w(&m, I + 4, 0xA0 | 1 << 10 | 3 << 16 | 1 << 25 | 1 << 13);
        run(&mut m, 4000);
        // Two bytes in, SCL held.
        assert_eq!(r(&m, I + 0x18) & 0x24, 4);
        assert_eq!(r(&m, I + 0x24), 0xA0);
        run(&mut m, 1000);
        assert_eq!((r(&m, I + 0x24), r(&m, I + 0x24)), (0xA1, 0xA2));
        assert_eq!(r(&m, I + 0x18), 0x21, "STOPF, bus free");
        w(&m, I + 0x1C, 0x20);
        assert_eq!(r(&m, I + 0x18), 1);
        assert_eq!(d.borrow().log, ["SW", "12", "SR", "P"]);
        assert_clean(&m);
    }

    #[test]
    fn a_missing_target_and_a_refused_byte_nack_and_stop() {
        let (mut m, _) = setup(1);
        w(&m, I, 1 | 1 << 4);
        w(&m, I + 4, 0x42 | 1 << 16 | 1 << 13);
        run(&mut m, 900);
        assert_eq!(r(&m, I + 0x18), 0x31);
        assert!(pending(&m, 23));
        w(&m, I + 0x1C, 0x30);
        w(&m, I + 4, 0xA0 | 2 << 16 | 1 << 25 | 1 << 13);
        run(&mut m, 800);
        w(&m, I + 0x28, 1);
        run(&mut m, 900);
        assert_eq!(r(&m, I + 0x18), 0x31);
        assert_clean(&m);
    }

    #[test]
    fn reload_continues_and_software_stops() {
        let (mut m, d) = setup(9);
        w(&m, I + 4, 0xA0 | 1 << 16 | 1 << 24 | 1 << 13);
        run(&mut m, 800);
        w(&m, I + 0x28, 1);
        run(&mut m, 700);
        assert_eq!(r(&m, I + 0x18) & 0xC0, 0x80, "TCR");
        w(&m, I + 4, 0xA0 | 1 << 16);
        w(&m, I + 0x28, 2);
        run(&mut m, 700);
        assert_eq!(r(&m, I + 0x18) & 0xC0, 0x40, "TC");
        w(&m, I + 4, 0xA0 | 1 << 14);
        run(&mut m, 100);
        assert_eq!(r(&m, I + 0x18), 0x21);
        assert_eq!(d.borrow().log, ["SW", "01", "02", "P"]);
        assert_clean(&m);
        w(&m, I + 8, 1 << 15 | 1 << 10); // 10-bit target addressing
        w(&m, I + 0x10, 0);
        w(&m, 0x4000_5814, 1); // I2C2 has no SMBus
        assert_eq!(errors(&m), [I + 8, I + 0x10, 0x4000_5814]);
    }
}

#[cfg(test)]
mod target_tests;
