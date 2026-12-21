//! SPI of the STM32F1/F2/F4 layout (RM0402 §26.7), master mode, full
//! duplex or transmit-only: DR/TXE/RXNE/BSY/OVR, byte time from the baud
//! prescaler. The selected target is the board's device on this bus (chip
//! select is a GPIO the device watches). I2S, CRC, slave mode, TI mode and
//! DMA requests are not modelled: enabling them is reported.

use super::{Domain, F4Hub};
use crate::peripherals::Peripheral;
use crate::system::System;

const RXNE: u32 = 1;
const TXE: u32 = 1 << 1;
const OVR: u32 = 1 << 6;
const BSY: u32 = 1 << 7;

pub struct Spi {
    pub index: u8,
    base: u32,
    irq: u16,
    domain: Domain,
    cr1: u32,
    cr2: u32,
    sr: u32,
    rx: u16,
    txbuf: Option<u16>,
    shifting: Option<(u16, u64)>,
    crcpr: u32,
    i2scfgr: u32,
    i2spr: u32,
}

impl Spi {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        let domain = if matches!(index, 1 | 4 | 5) { Domain::Pclk2 } else { Domain::Pclk1 };
        Spi {
            index,
            base,
            irq,
            domain,
            cr1: 0,
            cr2: 0,
            sr: TXE,
            rx: 0,
            txbuf: None,
            shifting: None,
            crcpr: 7,
            i2scfgr: 0,
            i2spr: 2,
        }
    }

    fn frame_cycles(&self, sys: &System, now: u64) -> u64 {
        let div = 2u64 << ((self.cr1 >> 3) & 7);
        let bits = if self.cr1 & (1 << 11) != 0 { 16 } else { 8 };
        sys.p.f4.clocks.borrow().cycles_for_ticks(self.domain, now, div * bits) - now
    }

    fn update_irq(&self, sys: &System) {
        let l = (self.cr2 & (1 << 7) != 0 && self.sr & TXE != 0)
            || (self.cr2 & (1 << 6) != 0 && self.sr & RXNE != 0)
            || (self.cr2 & (1 << 5) != 0 && self.sr & OVR != 0);
        sys.p.f4.irq_level(sys, self.irq, self.base, l);
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((w, end)) = self.shifting {
            if now < end {
                break;
            }
            self.shifting = None;
            let dev = sys.p.f4.spi_devs.borrow()[self.index as usize].clone();
            let r = match dev {
                Some(d) => d.borrow_mut().transfer(sys, w as u8) as u16,
                None => 0xFFFF,
            };
            let rx_only_tx = self.cr1 & (1 << 15) != 0 && self.cr1 & (1 << 14) != 0; // BIDI TX
            if !rx_only_tx {
                if self.sr & RXNE != 0 {
                    self.sr |= OVR;
                } else {
                    self.rx = r;
                    self.sr |= RXNE;
                }
            }
            if let Some(n) = self.txbuf.take() {
                let fc = self.frame_cycles(sys, end);
                self.shifting = Some((n, end + fc));
                self.sr |= TXE;
            }
        }
        self.update_irq(sys);
    }
}

impl Peripheral for Spi {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.cr1),
            0x04 => Some(self.cr2),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        let v = match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => {
                let busy = self.shifting.is_some() || self.txbuf.is_some();
                self.sr | if busy { BSY } else { 0 }
            }
            0x0C => {
                self.sr &= !RXNE;
                self.rx as u32
            }
            0x10 => self.crcpr,
            0x14 | 0x18 => 0,
            0x1C => self.i2scfgr,
            0x20 => self.i2spr,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        };
        self.update_irq(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
        match offset {
            0x00 => {
                self.cr1 = v & 0xFFFF;
                if v & (1 << 2) == 0 && v & (1 << 6) != 0 {
                    // Slave mode.
                    sys.strict_unmodelled(self.base + offset, true);
                }
                let spe = v & (1 << 6) != 0;
                if v & (1 << 13) != 0 || (spe && v & (1 << 15) != 0 && v & (1 << 14) == 0) || (spe && v & (1 << 10) != 0) {
                    // CRC, bidirectional receive, receive-only (the
                    // direction counts once the SPI is enabled).
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if v & (1 << 6) == 0 {
                    self.shifting = None;
                    self.txbuf = None;
                    self.sr |= TXE;
                }
            }
            0x04 => {
                self.cr2 = v & 0xF7;
                if v & 0x13 != 0 {
                    // DMA requests, TI frame format.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x08 => {
                // CRCERR is rc_w0.
                self.sr &= v | !(1 << 4);
            }
            0x0C => {
                let w = (v & 0xFFFF) as u16;
                if self.cr1 & (1 << 6) == 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                } else if self.shifting.is_none() {
                    let fc = self.frame_cycles(sys, now);
                    self.shifting = Some((w, now + fc));
                    self.sr |= TXE;
                    sys.request_resched();
                } else if self.txbuf.is_none() {
                    self.txbuf = Some(w);
                    self.sr &= !TXE;
                } else {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x10 => self.crcpr = v & 0xFFFF,
            0x1C => {
                self.i2scfgr = v & 0x0FBF;
                if v & (1 << 11) != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x20 => self.i2spr = v & 0x3FF,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update_irq(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.shifting.map(|s| s.1)
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Spi::new(self.index, self.base, self.irq);
        self.update_irq(sys);
    }
}
