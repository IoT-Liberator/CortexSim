//! STM32F0 SPI (RM0360 §24): controller mode, full duplex or transmit-only
//! wire use, 4 to 16 bit frames, the 32-bit receive and transmit FIFOs
//! with data packing, FRXTH, overrun, software or hardware NSS, DMA with
//! the odd-transfer bits.
//!
//! The target is the board's device on this bus (`F4Hub::spi_devs`): one
//! exchange per byte, most significant byte first for frames over 8 bits.
//! Without a device MISO reads all ones.
//!
//! Reported: target mode, receive-only and bidirectional modes, CRC, TI
//! frame format, LSB first with a frame other than 8 bits.

use super::{cycle_of, min_event, now_ps, ps_at, Req, PS};
use crate::peripherals::Peripheral;
use crate::system::System;
use std::collections::VecDeque;

const OVR: u32 = 1 << 6;
const MODF: u32 = 1 << 5;
const SPE: u32 = 1 << 6;

pub struct Spi {
    index: u8,
    base: u32,
    irq: u16,
    cr1: u32,
    cr2: u32,
    crcpr: u32,
    /// OVR and MODF; the rest of SR follows from the FIFOs.
    sr: u32,
    /// Frames; each takes one FIFO byte up to 8 bits, two above.
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    shifting: Option<(u16, u128)>,
    /// DR was read since OVR rose (first step of its clearing).
    dr_read: bool,
    last_rx: u16,
}

impl Spi {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        Spi {
            index, base, irq,
            cr1: 0, cr2: 0x0700, crcpr: 7, sr: 0,
            tx: VecDeque::new(), rx: VecDeque::new(),
            shifting: None, dr_read: false, last_rx: 0,
        }
    }

    fn bits(&self) -> u32 {
        (self.cr2 >> 8 & 15) + 1
    }
    fn fbytes(&self) -> usize {
        if self.bits() > 8 { 2 } else { 1 }
    }
    fn txe(&self) -> bool {
        self.tx.len() * self.fbytes() <= 2
    }
    fn rxne(&self) -> bool {
        self.rx.len() * self.fbytes() >= if self.cr2 & 1 << 12 != 0 { 1 } else { 2 }
    }
    fn status(&self) -> u32 {
        let lvl = |n: usize| match n * self.fbytes() { 0 => 0, 1 => 1, 2 => 2, _ => 3 } as u32;
        u32::from(self.rxne())
            | u32::from(self.txe()) << 1
            | self.sr
            | u32::from(self.shifting.is_some() || !self.tx.is_empty()) << 7
            | lvl(self.rx.len()) << 9
            | lvl(self.tx.len()) << 11
    }

    fn update(&self, sys: &System) {
        let c = |b: u32| self.cr2 & 1 << b != 0;
        let l = self.txe() && c(7) || self.rxne() && c(6) || self.sr != 0 && c(5);
        sys.p.f4.irq_level(sys, self.irq, self.base, l);
        let (tx, rx) = if self.index == 1 { (Req::Spi1Tx, Req::Spi1Rx) } else { (Req::Spi2Tx, Req::Spi2Rx) };
        // The last item of an odd packed transfer (LDMA_RX) raises the
        // request below the 16-bit threshold.
        let rx_due = self.rxne() || self.cr2 & 1 << 13 != 0 && !self.rx.is_empty() && self.shifting.is_none() && self.tx.is_empty();
        sys.p.f4.f0.dma_level(sys, tx, self.cr1 & SPE != 0 && c(1) && self.txe());
        sys.p.f4.f0.dma_level(sys, rx, c(0) && rx_due);
    }

    fn start(&mut self, sys: &System, at: u128) {
        if self.shifting.is_some() || self.cr1 & SPE == 0 || self.cr1 & 4 == 0 {
            return;
        }
        if let Some(f) = self.tx.pop_front() {
            let bit = (2u128 << (self.cr1 >> 3 & 7)) * PS / super::clocks(sys).pclk1 as u128;
            // An NSS pulse between frames adds one bit time (§24.4.12).
            let gap = u128::from(self.cr2 & 1 << 3 != 0 && self.cr2 & 4 != 0);
            self.shifting = Some((f, at + bit * (self.bits() as u128 + gap)));
            sys.request_resched();
        }
    }

    fn exchange(&self, sys: &System, f: u16) -> u16 {
        let Some(dev) = sys.p.f4.spi_devs.borrow()[self.index as usize].clone() else {
            return ((1u32 << self.bits()) - 1) as u16;
        };
        let mut d = dev.borrow_mut();
        if self.fbytes() == 2 {
            let hi = d.transfer(sys, (f >> 8) as u8) as u16;
            return hi << 8 | d.transfer(sys, f as u8) as u16;
        }
        let lsb = self.cr1 & 1 << 7 != 0;
        let rev = |b: u8| if lsb { b.reverse_bits() } else { b };
        rev(d.transfer(sys, rev(f as u8))) as u16
    }

    fn advance(&mut self, sys: &System, now: u128) {
        while let Some((f, end)) = self.shifting.filter(|s| s.1 <= now) {
            self.shifting = None;
            let r = self.exchange(sys, f) & ((1u32 << self.bits()) - 1) as u16;
            if (self.rx.len() + 1) * self.fbytes() > 4 {
                if self.sr & OVR == 0 {
                    self.dr_read = false;
                }
                self.sr |= OVR; // the new frame is lost
            } else {
                self.rx.push_back(r);
            }
            self.start(sys, end);
        }
    }

    fn put(&mut self, sys: &System, f: u16) {
        if (self.tx.len() + 1) * self.fbytes() > 4 || self.cr1 & SPE == 0 {
            // FIFO overflow, or a write with the SPI off (§24.4.9).
            sys.strict_unmodelled(self.base + 0xC, true);
            return;
        }
        self.tx.push_back(f & ((1u32 << self.bits()) - 1) as u16);
    }

    fn read_dr(&mut self, size: u8) -> u32 {
        self.dr_read = true;
        let mut pop = || {
            if let Some(f) = self.rx.pop_front() {
                self.last_rx = f;
            }
            self.last_rx as u32
        };
        let v = pop();
        // A halfword access unpacks two short frames.
        if self.fbytes() == 1 && size > 1 && !self.rx.is_empty() {
            let hi = self.rx.pop_front().unwrap_or(0);
            self.last_rx = hi;
            return v | (hi as u32) << 8;
        }
        v
    }

    fn write_dr(&mut self, sys: &System, size: u8, v: u32) {
        let last_odd = self.cr2 & 1 << 14 != 0 && self.cr2 & 2 != 0 && self.dma_last_tx(sys);
        self.put(sys, if self.fbytes() == 1 { v as u16 & 0xFF } else { v as u16 });
        if self.fbytes() == 1 && size > 1 && !last_odd {
            self.put(sys, v as u16 >> 8);
        }
        self.start(sys, now_ps(sys));
    }

    /// LDMA_TX: this packed write is the last one of the DMA channel.
    fn dma_last_tx(&self, sys: &System) -> bool {
        let ch = if self.index == 1 { 2 } else { 4 };
        // CNDTR counts down after the beat.
        sys.p.read(sys, 0x4002_000C + 20 * ch, 4) == 1
    }
}

impl Peripheral for Spi {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.read_sized(sys, offset, 4)
    }
    fn read_sized(&mut self, sys: &System, offset: u32, size: u8) -> u32 {
        self.advance(sys, now_ps(sys));
        let v = match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => {
                let v = self.status();
                if self.dr_read {
                    self.sr &= !OVR; // DR then SR read
                }
                v
            }
            0x0C => self.read_dr(size),
            0x10 => self.crcpr,
            0x14 | 0x18 => 0, // CRC never enabled
            _ => {
                sys.strict_unmodelled(self.base + offset, false); // no I2S
                0
            }
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.write_sized(sys, offset, 4, v)
    }
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        let now = now_ps(sys);
        self.advance(sys, now);
        let bad = |c: bool| {
            if c {
                sys.strict_unmodelled(self.base + offset, true);
            }
        };
        // Registers other than DR: the bridge repeats narrow data; the
        // registers are 16 bits wide.
        let r = if size == 1 { v & 0xFF | (v & 0xFF) << 8 } else { v & 0xFFFF };
        match offset & !3 {
            0x00 => {
                let on = r & SPE != 0;
                bad(on && (r & 4 == 0 || r & 0xA400 != 0));
                bad(on && r & 1 << 7 != 0 && self.bits() != 8);
                bad(self.cr1 & SPE != 0 && on && (r ^ self.cr1) & 0x3F != 0);
                self.cr1 = r;
                if r & 0x304 == 0x204 && self.cr2 & 4 == 0 && r & 1 << 9 != 0 {
                    // Controller with SSM and SSI 0: mode fault.
                    self.sr |= MODF;
                    self.cr1 &= !(SPE | 4);
                }
                if !on {
                    // The FIFOs are flushed when the SPI is off.
                    self.shifting = None;
                    self.tx.clear();
                }
                self.start(sys, now);
            }
            0x04 => {
                bad(r & 0x8010 != 0);
                let ds = if r >> 8 & 15 < 3 { 7 } else { r >> 8 & 15 };
                bad(self.cr1 & SPE != 0 && ds != self.cr2 >> 8 & 15);
                self.cr2 = r & 0x70FF | ds << 8;
            }
            // CRCERR is the only writable flag; MODF clears by an SR read
            // and a CR1 write, simplified to this write.
            0x08 => self.sr &= !MODF,
            0x0C => self.write_dr(sys, size, v),
            0x10 => self.crcpr = r,
            _ => bad(true),
        }
        self.update(sys);
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        min_event(self.shifting.map(|s| cycle_of(sys, s.1)), None)
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, ps_at(sys, now));
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.shifting.is_some()
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Spi::new(self.index, self.base, self.irq);
        self.update(sys);
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;
    use crate::soc::SpiDevice;
    use crate::system::System;
    use std::cell::RefCell;
    use std::rc::Rc;

    const S: u32 = 0x4001_3000;

    /// Answers each byte with its complement.
    struct Inv(Vec<u8>);
    impl SpiDevice for Inv {
        fn transfer(&mut self, _s: &System, b: u8) -> u8 {
            self.0.push(b);
            !b
        }
    }

    #[test]
    fn a_halfword_write_packs_two_bytes() {
        let mut m = clocked();
        let d = Rc::new(RefCell::new(Inv(vec![])));
        m.sys.p.f4.spi_devs.borrow_mut()[1] = Some(d.clone());
        w(&m, S + 4, 0x0700);
        w(&m, S, 1 << 9 | 1 << 8 | 1 << 6 | 1 << 2);
        assert_eq!(r(&m, S + 8), 2);
        m.sys.p.write(&m.sys, S + 0xC, 2, 0x2211);
        assert_eq!(r(&m, S + 8) & 0x1882, 0x0882, "busy, one byte left, TXE");
        run(&mut m, 33);
        assert_eq!(d.borrow().0, [0x11, 0x22]);
        assert_eq!(r(&m, S + 8), 1 | 2 | 2 << 9);
        assert_eq!(m.sys.p.read(&m.sys, S + 0xC, 2), 0xDDEE);
        // A byte write sends one; FRXTH decides when RXNE comes.
        m.sys.p.write(&m.sys, S + 0xC, 1, 0x33);
        run(&mut m, 17);
        assert_eq!(r(&m, S + 8), 2 | 1 << 9, "one byte is below the threshold");
        w(&m, S + 4, 0x1700);
        assert_eq!(r(&m, S + 8) & 1, 1);
        assert_eq!(m.sys.p.read(&m.sys, S + 0xC, 1), 0xCC);
        assert_clean(&m);
    }

    #[test]
    fn overrun_and_its_clearing() {
        let mut m = clocked();
        w(&m, S + 4, 0x0F00);
        w(&m, S, 1 << 9 | 1 << 8 | 1 << 6 | 1 << 2);
        for v in [1, 2] {
            m.sys.p.write(&m.sys, S + 0xC, 2, v);
        }
        run(&mut m, 40);
        m.sys.p.write(&m.sys, S + 0xC, 2, 3);
        run(&mut m, 70);
        assert_eq!(r(&m, S + 8) & 0x641, 0x641);
        assert_eq!(r(&m, S + 0xC), 0xFFFF);
        assert_eq!(r(&m, S + 8) & 0x40, 0x40);
        assert_eq!(r(&m, S + 8) & 0x40, 0);
        assert_clean(&m);
    }

    #[test]
    fn unsupported_modes_are_reported() {
        let m = clocked();
        w(&m, S, 1 << 6 | 1 << 9 | 1 << 8); // target mode
        w(&m, S, 0);
        w(&m, S + 4, 0x0710); // TI format
        w(&m, S + 0xC, 1); // SPI off
        assert_eq!(errors(&m), [S, S + 4, S + 0xC, S + 0xC]);
        w(&m, S, 1 << 9 | 1 << 2);
        assert_eq!((r(&m, S + 8) & 0x20, r(&m, S) & 4), (0x20, 0), "MODF");
    }
}
