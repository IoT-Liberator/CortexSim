//! ADC0/ADC1 (UM ch. 12): single, scan and continuous conversion of the
//! routine sequence from a software start, sample times, resolution,
//! alignment, calibration, the analog watchdog, and DMA (ADC0). Input codes
//! come from `Shared::analog`.
//!
//! Reported when used: external triggers, discontinuous and synchronous
//! modes, oversampling, a conversion before calibration is allowed. The
//! inserted sequence of the F1 is not in the manual revision used; its
//! registers are unmodelled.

use super::{dma_line, req};
use crate::f4::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;

const WDE: u32 = 1;
const EOC: u32 = 1 << 1;
const STRC: u32 = 1 << 4;

const SM: u32 = 1 << 8;
const WDSC: u32 = 1 << 9;
const RWDEN: u32 = 1 << 23;

const ADCON: u32 = 1;
const CTN: u32 = 1 << 1;
const CLB: u32 = 1 << 2;
const RSTCLB: u32 = 1 << 3;
const DMA: u32 = 1 << 8;
const DAL: u32 = 1 << 11;
const ETSRC: u32 = 7 << 17;
const ETERC: u32 = 1 << 20;
const SWRCST: u32 = 1 << 22;
const TSVREN: u32 = 1 << 23;

/// Twice the sample time in CK_ADC cycles, by SPTn.
const SAMPLE2: [u64; 8] = [3, 15, 27, 57, 83, 111, 143, 479];
/// Calibration: 3.275 us at 40 MHz (datasheet table 4-25), 131 cycles.
const CALIBRATION: u64 = 131;

pub struct Adc {
    index: u8,
    base: u32,
    irq: u16,
    stat: u32,
    ctl0: u32,
    ctl1: u32,
    sampt: [u32; 2],
    wdt: [u32; 2],
    rsq: [u32; 3],
    ovs: u32,
    data: u32,
    /// Position in the sequence and cycle the conversion ends.
    conv: Option<(u32, u64)>,
    calib: Option<u64>,
    /// RDATA holds a value the DMA has not taken.
    dma_pending: bool,
}

impl Adc {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        Adc {
            index,
            base,
            irq,
            stat: 0,
            ctl0: 0,
            ctl1: 0,
            sampt: [0; 2],
            wdt: [0xFFF, 0],
            rsq: [0; 3],
            ovs: 0,
            data: 0,
            conv: None,
            calib: None,
            dma_pending: false,
        }
    }

    /// Channel at sequence position `i`.
    fn channel(&self, i: u32) -> u32 {
        self.rsq[2 - (i / 6) as usize] >> (5 * (i % 6)) & 0x1F
    }

    fn len(&self) -> u32 {
        if self.ctl0 & SM != 0 { (self.rsq[0] >> 20 & 0xF) + 1 } else { 1 }
    }

    /// Cycle `halves` half periods of CK_ADC after `from`.
    fn after(&self, sys: &System, from: u64, halves: u64) -> u64 {
        let hclk = sys.p.f4.clocks.borrow().current().hclk as u64;
        let den = 2 * sys.p.f4.gd.adc_hz.get().max(1) as u64;
        from + (halves * hclk).div_ceil(den)
    }

    fn resolution(&self) -> u32 {
        12 - 2 * (self.ovs >> 12 & 3)
    }

    fn begin(&mut self, sys: &System, i: u32, from: u64) {
        let ch = self.channel(i);
        let internal_off = ch >= 16 && (self.index != 0 || self.ctl1 & TSVREN == 0);
        if ch > 17 || internal_off {
            // No such channel, or the internal ones without TSVREN.
            sys.strict_unmodelled(self.base + 0x34 - 4 * (i / 6), true);
        }
        let spt = if ch < 10 { self.sampt[1] >> (3 * ch) } else { self.sampt[0] >> (3 * (ch - 10).min(7)) } & 7;
        // Conversion: 12.5 cycles at 12 bits, two fewer per step down.
        let halves = SAMPLE2[spt as usize] + 2 * self.resolution() as u64 + 1;
        self.conv = Some((i, self.after(sys, from, halves)));
        self.stat |= STRC;
        sys.request_resched();
    }

    fn finish(&mut self, sys: &System, i: u32) {
        let ch = self.channel(i);
        let code = sys.p.f4.gd.analog.borrow().get(ch as usize).copied().unwrap_or(0) as u32 & 0xFFF;
        let res = self.resolution();
        let v = code >> (12 - res);
        // MSB alignment: 12-bit data in bits 15:4 (6-bit data in 7:2).
        self.data = if self.ctl1 & DAL == 0 {
            v
        } else if res == 6 {
            v << 2
        } else {
            v << (16 - res)
        };
        let watched = self.ctl0 & RWDEN != 0 && (self.ctl0 & WDSC == 0 || self.ctl0 & 0x1F == ch);
        if watched && (code > self.wdt[0] || code < self.wdt[1]) {
            self.stat |= WDE;
        }
        self.dma_pending = self.ctl1 & DMA != 0;
    }

    fn advance(&mut self, sys: &System, now: u64) {
        if self.calib.is_some_and(|t| now >= t) {
            self.calib = None;
            self.ctl1 &= !CLB;
        }
        while let Some((i, end)) = self.conv {
            if now < end {
                break;
            }
            self.conv = None;
            self.finish(sys, i);
            if i + 1 < self.len() {
                self.begin(sys, i + 1, end);
            } else {
                self.stat |= EOC;
                if self.ctl1 & CTN != 0 {
                    self.begin(sys, 0, end);
                }
            }
        }
        self.update(sys);
    }

    fn update(&self, sys: &System) {
        let s = self.stat;
        let irq = (s & EOC != 0 && self.ctl0 & (1 << 5) != 0) || (s & WDE != 0 && self.ctl0 & (1 << 6) != 0);
        sys.p.f4.irq_level(sys, self.irq, self.base, irq);
        if self.index == 0 {
            dma_line(sys, req::ADC0, self.dma_pending && self.ctl1 & DMA != 0);
        }
    }

    fn write_ctl1(&mut self, sys: &System, v: u32, now: u64) {
        let was = self.ctl1;
        let report = || sys.strict_unmodelled(self.base + 0x08, true);
        // Reserved bits; DMA on ADC1, which has no request line; an
        // external trigger source enabled.
        if v & 0xFF21_F6F0 != 0
            || (self.index != 0 && v & (DMA | TSVREN) != 0)
            || (v & ETERC != 0 && v & ETSRC != ETSRC)
        {
            report();
        }
        self.ctl1 = v & 0x009E_0903 | was & CLB;
        if v & ADCON == 0 {
            // Off: held in reset, a conversion is abandoned.
            self.conv = None;
            self.calib = None;
            self.ctl1 &= !CLB;
            return;
        }
        if was & ADCON != 0 && v == was {
            // On the STM32F1 a second write of ADCON starts a conversion;
            // the GD32F30x manual does not mention it.
            report();
        }
        // RSTCLB clears itself at once.
        if v & CLB != 0 && self.calib.is_none() {
            if was & ADCON == 0 {
                report(); // calibration needs ADCON set 14 cycles before
            }
            self.ctl1 |= CLB;
            self.calib = Some(self.after(sys, now, 2 * CALIBRATION));
            sys.request_resched();
        }
        let _ = RSTCLB;
        if v & SWRCST != 0 {
            let hz = sys.p.f4.gd.adc_hz.get();
            if v & ETSRC != ETSRC || v & ETERC == 0 {
                return; // SWRCST is only a trigger when selected
            }
            if was & ADCON == 0 || self.calib.is_some() || self.conv.is_some() || !(100_000..=40_000_000).contains(&hz) {
                // Not powered up, calibrating, already converting, or
                // CK_ADC outside the datasheet limits.
                report();
                return;
            }
            self.begin(sys, 0, now);
        }
    }
}

impl Peripheral for Adc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, F4Hub::now(sys));
        let v = match offset {
            0x00 => self.stat,
            0x04 => self.ctl0,
            0x08 => self.ctl1,
            0x0C | 0x10 => self.sampt[(offset as usize - 0x0C) / 4],
            0x24 | 0x28 => self.wdt[(offset as usize - 0x24) / 4],
            0x2C..=0x34 => self.rsq[(offset as usize - 0x2C) / 4],
            0x4C => {
                // The DMA's read leaves EOC set: the manual's scan procedure
                // with DMA waits for it (12.4.6), although 12.7.1 says a
                // read of RDATA clears it.
                if !self.dma_pending {
                    self.stat &= !EOC;
                }
                self.dma_pending = false;
                self.data
            }
            0x80 => self.ovs,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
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
            0x00 => self.stat &= v | !(WDE | EOC | STRC),
            0x04 => {
                // Synchronous and discontinuous modes, reserved bits.
                if v & !(0x0080_0360) & !0x1F != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.ctl0 = v;
            }
            0x08 => self.write_ctl1(sys, v, now),
            0x0C => self.sampt[0] = v & 0x00FF_FFFF,
            0x10 => self.sampt[1] = v & 0x3FFF_FFFF,
            0x24 | 0x28 => self.wdt[(offset as usize - 0x24) / 4] = v & 0xFFF,
            0x2C => self.rsq[0] = v & 0x00FF_FFFF,
            0x30 | 0x34 => self.rsq[(offset as usize - 0x2C) / 4] = v & 0x3FFF_FFFF,
            0x80 => {
                if v & !0x3000 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.ovs = v & 0x3FFD;
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        match (self.conv.map(|c| c.1), self.calib) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Adc::new(self.index, self.base, self.irq);
        self.update(sys);
    }

    fn is_enabled(&self) -> bool {
        self.conv.is_some()
    }
}
