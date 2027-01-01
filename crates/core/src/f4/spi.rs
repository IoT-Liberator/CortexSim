//! SPI of the STM32F1/F2/F4 layout (RM0402 §26.7), master mode: full
//! duplex, transmit-only and receive-only on one or two lines, 8- and
//! 16-bit frames in either bit order, CRC, DMA requests, overrun and mode
//! fault. The frame time follows the baud prescaler. The selected target is
//! the board's device on this bus (chip select is a GPIO the device
//! watches); a 16-bit frame reaches it as two bytes in wire order.
//!
//! Not modelled (reported): slave mode, TI frame format, I2S, and the
//! automatic CRC frame at the end of a DMA transfer. The NSS input pin is
//! taken as high, so a mode fault comes from SSI only. Clearing SPE drops a
//! frame in flight.

use crate::st::dma::Request;
use crate::st::Domain;
use crate::peripherals::Peripheral;
use crate::system::System;

const RXNE: u32 = 1;
const TXE: u32 = 1 << 1;
const CRCERR: u32 = 1 << 4;
const MODF: u32 = 1 << 5;
const OVR: u32 = 1 << 6;
const BSY: u32 = 1 << 7;

const MSTR: u32 = 1 << 2;
const SPE: u32 = 1 << 6;
const LSBFIRST: u32 = 1 << 7;
const SSI: u32 = 1 << 8;
const SSM: u32 = 1 << 9;
const RXONLY: u32 = 1 << 10;
const DFF: u32 = 1 << 11;
const CRCNEXT: u32 = 1 << 12;
const CRCEN: u32 = 1 << 13;
const BIDIOE: u32 = 1 << 14;
const BIDIMODE: u32 = 1 << 15;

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
    /// Frame on the wire: data, end cycle, whether it is the CRC frame.
    shifting: Option<(u16, u64, bool)>,
    crcpr: u32,
    rxcrc: u32,
    txcrc: u32,
    i2scfgr: u32,
    i2spr: u32,
    /// Clearing sequences: DR was read with OVR set; SR was accessed with
    /// MODF set.
    ovr_dr_read: bool,
    modf_sr_seen: bool,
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
            rxcrc: 0,
            txcrc: 0,
            i2scfgr: 0,
            i2spr: 2,
            ovr_dr_read: false,
            modf_sr_seen: false,
        }
    }

    fn bits(&self) -> u32 {
        if self.cr1 & DFF != 0 { 16 } else { 8 }
    }

    fn frame_cycles(&self, sys: &System, now: u64) -> u64 {
        let div = 2u64 << ((self.cr1 >> 3) & 7);
        sys.p.soc.clocks.borrow().cycles_for_ticks(self.domain, now, div * self.bits() as u64) - now
    }

    /// Master receive-only (two lines, or one line as input): the clock
    /// runs as long as SPE is set.
    fn receive_only(&self) -> bool {
        self.cr1 & (SPE | MSTR) == SPE | MSTR
            && (self.cr1 & RXONLY != 0 && self.cr1 & BIDIMODE == 0 || self.cr1 & (BIDIMODE | BIDIOE) == BIDIMODE)
    }

    fn update_irq(&self, sys: &System) {
        let l = (self.cr2 & (1 << 7) != 0 && self.sr & TXE != 0)
            || (self.cr2 & (1 << 6) != 0 && self.sr & RXNE != 0)
            || (self.cr2 & (1 << 5) != 0 && self.sr & (OVR | MODF | CRCERR) != 0);
        sys.p.soc.irq_level(sys, self.irq, self.base, l);
        if let (Some(rx), Some(tx)) = (Request::spi(self.index, false), Request::spi(self.index, true)) {
            let on = self.cr1 & SPE != 0;
            sys.p.st.dma_request(sys, rx, self.cr2 & 1 != 0 && self.sr & RXNE != 0);
            sys.p.st.dma_request(sys, tx, on && self.cr2 & 2 != 0 && self.sr & TXE != 0);
        }
    }

    /// CRC over one frame, most significant bit first (RM0402 §26.3.10).
    fn crc(&self, crc: u32, w: u16) -> u32 {
        let n = self.bits();
        let (top, mask) = (1u32 << (n - 1), (1u32 << n) - 1);
        let mut c = (crc ^ self.order(w) as u32) & mask;
        for _ in 0..n {
            c = if c & top != 0 { (c << 1) ^ self.crcpr } else { c << 1 } & mask;
        }
        c
    }

    /// A frame's data in wire order as most significant bit first.
    fn order(&self, w: u16) -> u16 {
        match (self.cr1 & LSBFIRST != 0, self.bits()) {
            (false, _) => w,
            (true, 8) => (w as u8).reverse_bits() as u16,
            _ => w.reverse_bits(),
        }
    }

    fn exchange(&self, sys: &System, w: u16) -> u16 {
        let dev = sys.p.soc.spi_devs.borrow()[self.index as usize].clone();
        let w = self.order(w);
        let r = match dev {
            Some(d) => {
                let mut d = d.borrow_mut();
                if self.bits() == 16 {
                    let hi = d.transfer(sys, (w >> 8) as u8) as u16;
                    hi << 8 | d.transfer(sys, w as u8) as u16
                } else {
                    d.transfer(sys, w as u8) as u16
                }
            }
            None => (0xFFFFu32 >> (16 - self.bits())) as u16,
        };
        self.order(r)
    }

    /// Put the next frame on the wire at `at`, if there is one.
    fn next_frame(&mut self, sys: &System, at: u64) {
        let (w, crc) = if let Some(w) = self.txbuf.take() {
            self.sr |= TXE;
            (w, false)
        } else if self.cr1 & (CRCEN | CRCNEXT) == CRCEN | CRCNEXT {
            self.cr1 &= !CRCNEXT;
            (self.order(self.txcrc as u16), true)
        } else if self.receive_only() {
            (0xFFFF, false)
        } else {
            return;
        };
        let fc = self.frame_cycles(sys, at);
        self.shifting = Some((w, at + fc, crc));
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((w, end, crc)) = self.shifting {
            if now < end {
                break;
            }
            self.shifting = None;
            let r = self.exchange(sys, w);
            if self.cr1 & CRCEN != 0 {
                if crc {
                    if self.order(r) as u32 != self.rxcrc {
                        self.sr |= CRCERR;
                    }
                } else {
                    self.txcrc = self.crc(self.txcrc, w);
                    self.rxcrc = self.crc(self.rxcrc, r);
                }
            }
            let transmit_only = self.cr1 & BIDIMODE != 0 && self.cr1 & BIDIOE != 0;
            if !transmit_only {
                if self.sr & RXNE != 0 {
                    self.sr |= OVR;
                    self.ovr_dr_read = false;
                } else {
                    self.rx = r;
                    self.sr |= RXNE;
                }
            }
            self.next_frame(sys, end);
        }
        self.update_irq(sys);
    }

    fn write_cr1(&mut self, sys: &System, now: u64, v: u32) {
        let old = self.cr1;
        self.cr1 = v & 0xFFFF;
        if self.modf_sr_seen {
            self.sr &= !MODF;
            self.modf_sr_seen = false;
        }
        if v & (SPE | MSTR) == SPE {
            // Slave mode.
            sys.strict_unmodelled(self.base, true);
        }
        if v & (MSTR | SSM | SSI) == MSTR | SSM {
            // The internal NSS of a master is low: mode fault.
            self.sr |= MODF;
            self.modf_sr_seen = false;
            self.cr1 &= !(MSTR | SPE);
        }
        if v & CRCEN != 0 && self.cr2 & 2 != 0 && v & SPE != 0 {
            // The CRC frame after the last DMA item is not sent.
            sys.strict_unmodelled(self.base, true);
        }
        if v & CRCEN != 0 && old & CRCEN == 0 {
            self.rxcrc = 0;
            self.txcrc = 0;
        }
        if self.cr1 & SPE == 0 {
            self.shifting = None;
            self.txbuf = None;
            self.sr |= TXE;
        } else if self.shifting.is_none() && (self.receive_only() || v & CRCNEXT != 0) {
            self.next_frame(sys, now);
            sys.request_resched();
        }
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
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        let v = match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => {
                let busy = self.shifting.is_some() || self.txbuf.is_some();
                let v = self.sr | if busy { BSY } else { 0 };
                // OVR clears with a DR read followed by this SR read.
                if self.ovr_dr_read {
                    self.sr &= !OVR;
                    self.ovr_dr_read = false;
                }
                self.modf_sr_seen = self.sr & MODF != 0;
                v
            }
            0x0C => {
                self.sr &= !RXNE;
                self.ovr_dr_read = self.sr & OVR != 0;
                self.rx as u32
            }
            0x10 => self.crcpr,
            0x14 => self.rxcrc,
            0x18 => self.txcrc,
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
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        match offset {
            0x00 => self.write_cr1(sys, now, v),
            0x04 => {
                self.cr2 = v & 0xF7;
                if v & 0x10 != 0 {
                    // TI frame format.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x08 => {
                // CRCERR is rc_w0; an access of SR arms the MODF clear.
                self.sr &= v | !CRCERR;
                self.modf_sr_seen = self.sr & MODF != 0;
            }
            0x0C => {
                let w = (v & 0xFFFF) as u16;
                if self.cr1 & SPE == 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                } else if self.txbuf.is_some() {
                    // The byte waiting is overwritten and lost.
                    sys.strict_unmodelled(self.base + offset, true);
                    self.txbuf = Some(w);
                } else {
                    self.txbuf = Some(w);
                    self.sr &= !TXE;
                    if self.shifting.is_none() {
                        self.next_frame(sys, now);
                        sys.request_resched();
                    }
                }
            }
            0x10 => self.crcpr = v & 0xFFFF,
            0x14 | 0x18 => {} // read-only
            0x1C => {
                self.i2scfgr = v & 0x1FBF;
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

    fn shift_time(&mut self, cycles: u64) {
        self.shifting = self.shifting.map(|s| (s.0, s.1 + cycles, s.2));
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Spi::new(self.index, self.base, self.irq);
        self.update_irq(sys);
    }
}
