//! SPI (UM ch. 19) as a full-duplex or transmit-only master with 8 or 16
//! bit frames, DMA requests and the overrun and configuration error flags.
//! Targets attach through `F4Hub::spi_devs`; a 16-bit frame is two bytes,
//! the first one on the wire first.
//!
//! Reported when enabled: slave mode, receive-only and bidirectional
//! reception, CRC, TI mode, NSS pulses, I2S and the quad mode of SPI0.
//! With hardware NSS as an input (SWNSSEN and NSSDRV clear) the pin is
//! taken as high.

use super::{dma_line, req};
use crate::f4::Domain;
use crate::peripherals::Peripheral;
use crate::system::System;

const RBNE: u32 = 1;
const TBE: u32 = 1 << 1;
const CONFERR: u32 = 1 << 5;
const RXORERR: u32 = 1 << 6;
const TRANS: u32 = 1 << 7;

const MSTMOD: u32 = 1 << 2;
const SPIEN: u32 = 1 << 6;
const LF: u32 = 1 << 7;
const SWNSS: u32 = 1 << 8;
const SWNSSEN: u32 = 1 << 9;
const RO: u32 = 1 << 10;
const FF16: u32 = 1 << 11;
const CRC: u32 = 3 << 12;
const BDOEN: u32 = 1 << 14;
const BDEN: u32 = 1 << 15;

pub struct Spi {
    index: u8,
    base: u32,
    irq: u16,
    ctl0: u32,
    ctl1: u32,
    stat: u32,
    rx: u16,
    /// Transmit buffer, and the frame shifting with the cycle it ends.
    tx: Option<u16>,
    shift: Option<(u16, u64)>,
    poly: u32,
    /// Clear sequences: DATA read with RXORERR set, STAT accessed with
    /// CONFERR set.
    ovr_data_read: bool,
    conf_stat_seen: bool,
}

impl Spi {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        Spi {
            index,
            base,
            irq,
            ctl0: 0,
            ctl1: 0,
            stat: TBE,
            rx: 0,
            tx: None,
            shift: None,
            poly: 7,
            ovr_data_read: false,
            conf_stat_seen: false,
        }
    }

    fn end_of_frame(&self, sys: &System, from: u64) -> u64 {
        let bits = if self.ctl0 & FF16 != 0 { 16 } else { 8 };
        let ticks = (2u64 << (self.ctl0 >> 3 & 7)) * bits;
        let d = if self.index == 1 { Domain::Pclk2 } else { Domain::Pclk1 };
        sys.p.soc.clocks.borrow().cycles_for_ticks(d, from, ticks)
    }

    fn update(&self, sys: &System) {
        let (s, c) = (self.stat, self.ctl1);
        let irq = (c & 1 << 7 != 0 && s & TBE != 0)
            || (c & 1 << 6 != 0 && s & RBNE != 0)
            || (c & 1 << 5 != 0 && s & (RXORERR | CONFERR) != 0);
        sys.p.soc.irq_level(sys, self.irq, self.base, irq);
        let on = self.ctl0 & SPIEN != 0;
        dma_line(sys, req::spi(self.index, false), on && c & 1 != 0 && s & RBNE != 0);
        dma_line(sys, req::spi(self.index, true), on && c & 2 != 0 && s & TBE != 0);
    }

    /// One frame on the wire.
    fn exchange(&self, sys: &System, w: u16) -> u16 {
        let dev = sys.p.soc.spi_devs.borrow()[self.index as usize].clone();
        let Some(dev) = dev else { return if self.ctl0 & FF16 != 0 { 0xFFFF } else { 0xFF } };
        let mut dev = dev.borrow_mut();
        // LSB first: the target still samples its own MSB first.
        let lf = self.ctl0 & LF != 0;
        if self.ctl0 & FF16 == 0 {
            let b = if lf { (w as u8).reverse_bits() } else { w as u8 };
            let r = dev.transfer(sys, b);
            (if lf { r.reverse_bits() } else { r }) as u16
        } else {
            let w = if lf { w.reverse_bits() } else { w };
            let hi = dev.transfer(sys, (w >> 8) as u8) as u16;
            let r = hi << 8 | dev.transfer(sys, w as u8) as u16;
            if lf { r.reverse_bits() } else { r }
        }
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((w, end)) = self.shift {
            if now < end {
                break;
            }
            let r = self.exchange(sys, w);
            // One-wire transmission receives nothing.
            if self.ctl0 & BDEN == 0 {
                if self.stat & RBNE != 0 {
                    self.stat |= RXORERR; // the new frame is lost
                } else {
                    self.rx = r;
                    self.stat |= RBNE;
                }
            }
            self.shift = self.tx.take().map(|n| (n, self.end_of_frame(sys, end)));
            self.stat |= TBE;
        }
        self.update(sys);
    }
}

impl Peripheral for Spi {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, crate::soc::Soc::now(sys));
        let v = match offset {
            0x00 => self.ctl0,
            0x04 => self.ctl1,
            0x08 => {
                let v = self.stat | if self.shift.is_some() { TRANS } else { 0 };
                if self.ovr_data_read {
                    self.stat &= !RXORERR;
                    self.ovr_data_read = false;
                }
                self.conf_stat_seen = self.stat & CONFERR != 0;
                v
            }
            0x0C => {
                self.stat &= !RBNE;
                self.ovr_data_read = self.stat & RXORERR != 0;
                self.rx as u32
            }
            0x10 => self.poly,
            // I2SCTL and I2SPSC out of reset (writes are reported).
            0x1C => 0,
            0x20 => 2,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        let report = || sys.strict_unmodelled(self.base + offset, true);
        match offset {
            0x00 => {
                let en = v & SPIEN != 0;
                let rx_only = v & RO != 0 || v & (BDEN | BDOEN) == BDEN;
                if v & !0xFFFF != 0 || v & CRC != 0 || (en && (v & MSTMOD == 0 || rx_only)) {
                    report();
                }
                if en && self.shift.is_some() && (v ^ self.ctl0) & 0xFFBF != 0 {
                    report(); // reconfigured during a frame
                }
                self.ctl0 = v & 0xFFFF;
                if self.conf_stat_seen {
                    self.stat &= !CONFERR;
                    self.conf_stat_seen = false;
                }
                if v & (SWNSSEN | SWNSS | MSTMOD) == SWNSSEN | MSTMOD {
                    // NSS low on a master: configuration error, the SPI
                    // leaves master mode and stops.
                    self.stat |= CONFERR;
                    self.ctl0 &= !(SPIEN | MSTMOD);
                }
                if self.ctl0 & SPIEN == 0 {
                    self.shift = None;
                    self.tx = None;
                    self.stat |= TBE;
                }
            }
            0x04 => {
                if v & !0xE7 != 0 {
                    report(); // NSS pulse, TI mode, reserved bits
                }
                self.ctl1 = v & 0xFF;
            }
            0x08 => self.conf_stat_seen = self.stat & CONFERR != 0,
            0x0C => {
                if self.ctl0 & SPIEN == 0 || self.tx.is_some() {
                    // SPI off, or the buffered frame overwritten.
                    report();
                } else if self.shift.is_none() {
                    self.shift = Some((v as u16, self.end_of_frame(sys, now)));
                    sys.request_resched();
                } else {
                    self.tx = Some(v as u16);
                    self.stat &= !TBE;
                }
            }
            0x10 => self.poly = v & 0xFFFF,
            0x1C if v == 0 => {}
            0x20 if v == 2 => {}
            _ => report(),
        }
        self.update(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.shift.map(|s| s.1)
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Spi::new(self.index, self.base, self.irq);
        self.update(sys);
    }

    fn is_enabled(&self) -> bool {
        self.shift.is_some()
    }
}
