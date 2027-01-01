//! ADC1 of the STM32F412 (RM0402 §13): regular and injected groups with
//! scan, continuous and discontinuous conversion, software, timer and EXTI
//! triggers, end-of-conversion selection, overrun, DMA with DDS, analog
//! watchdog, sampling times, resolutions and data alignment.
//!
//! The inputs are voltages in the hub (`Signals::adc_mv` for IN0-IN15,
//! default 0; `vref_mv`, `vbat_mv`, `temp_dc`), sampled at the end of the
//! conversion without noise, offset or gain error. IN16 is not connected;
//! IN17 is VREFINT (1.21 V typical, DS11139 embedded reference voltage),
//! IN18 the temperature sensor (0.76 V at 25 deg C, 2.5 mV per deg C) or
//! VBAT/4.
//!
//! INFERRED: the timer CCx triggers follow the edges of OCxREF with the
//! channel enabled; the watchdog thresholds compare with the result left
//! aligned to 12 bits; a regular trigger during a regular sequence is
//! ignored. Writing SQRx or JSQR during a conversion restarts the converter
//! on the part (and has an erratum, ES0305 §2.6.1): reported. The
//! stabilisation time after ADON and a clock above 36 MHz are not checked.

use crate::st::dma::Request;
use crate::st::signals::{self, oc_bit, trgo_bit, HwEvent};
use crate::st::Domain;
use crate::peripherals::Peripheral;
use crate::system::System;

const AWD: u32 = 1;
const EOC: u32 = 1 << 1;
const JEOC: u32 = 1 << 2;
const JSTRT: u32 = 1 << 3;
const STRT: u32 = 1 << 4;
const OVR: u32 = 1 << 5;

const CR1_JAUTO: u32 = 1 << 10;
const CR1_SCAN: u32 = 1 << 8;
const CR1_DISCEN: u32 = 1 << 11;
const CR1_JDISCEN: u32 = 1 << 12;
const CR2_ADON: u32 = 1;
const CR2_CONT: u32 = 1 << 1;
const CR2_DMA: u32 = 1 << 8;
const CR2_DDS: u32 = 1 << 9;
const CR2_EOCS: u32 = 1 << 10;
const CR2_ALIGN: u32 = 1 << 11;
const CR2_JSWSTART: u32 = 1 << 22;
const CR2_SWSTART: u32 = 1 << 30;

/// Trigger source of EXTSEL / JEXTSEL.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Trig {
    Cc(u8, u8),
    Trgo(u8),
    Exti(u8),
}

/// RM0402 §13.13.3, EXTSEL (channels 0-based).
const EXTSEL: [Trig; 16] = {
    use Trig::*;
    [
        Cc(1, 0), Cc(1, 1), Cc(1, 2), Cc(2, 1), Cc(2, 2), Cc(2, 3), Trgo(2), Cc(3, 0),
        Trgo(3), Cc(4, 3), Cc(5, 0), Cc(5, 1), Cc(5, 2), Cc(8, 0), Trgo(8), Exti(11),
    ]
};
/// JEXTSEL.
const JEXTSEL: [Trig; 16] = {
    use Trig::*;
    [
        Cc(1, 3), Trgo(1), Cc(2, 0), Trgo(2), Cc(3, 1), Cc(3, 3), Cc(4, 0), Cc(4, 1),
        Cc(4, 2), Trgo(4), Cc(5, 3), Trgo(5), Cc(8, 1), Cc(8, 2), Cc(8, 3), Exti(15),
    ]
};

impl Trig {
    fn interest(self) -> u128 {
        match self {
            Trig::Cc(t, c) => oc_bit(t, c),
            Trig::Trgo(t) => trgo_bit(t),
            Trig::Exti(_) => signals::EXTI,
        }
    }
    /// Does `ev` trigger with edge selection `en` (EXTEN)?
    fn fires(self, ev: HwEvent, en: u32) -> bool {
        let edge = match (self, ev) {
            (Trig::Cc(t, c), HwEvent::Oc { timer, channel, edge }) if (t, c) == (timer, channel) => edge,
            (Trig::Trgo(t), HwEvent::Trgo { timer, edge }) if t == timer => edge,
            // EXTI already selected the edge.
            (Trig::Exti(l), HwEvent::Exti { line }) => return l == line && en != 0,
            _ => return false,
        };
        (en & 1 != 0 && edge.rises()) || (en & 2 != 0 && edge.falls())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Group {
    Regular,
    Injected,
}

pub struct Adc {
    base: u32,
    irq: u16,
    sr: u32,
    cr1: u32,
    cr2: u32,
    smpr: [u32; 2],
    jofr: [u32; 4],
    htr: u32,
    ltr: u32,
    sqr: [u32; 3],
    jsqr: u32,
    jdr: [u32; 4],
    dr: u32,
    ccr: u32,
    /// Conversion in progress: group and end cycle.
    conv: Option<(Group, u64)>,
    /// Position in the regular and the injected sequence.
    pos: usize,
    jpos: usize,
    /// Conversions left of a discontinuous subgroup.
    sub: usize,
    /// A regular sequence is running or waits behind the injected group.
    regular: bool,
    injected: bool,
    /// The DMA request line.
    request: bool,
    /// DDS = 0 and the DMA moved its last item: no more requests until
    /// the DMA bit is written again.
    dma_stopped: bool,
}

impl Adc {
    pub fn new(base: u32, irq: u16) -> Self {
        Adc {
            base,
            irq,
            sr: 0,
            cr1: 0,
            cr2: 0,
            smpr: [0; 2],
            jofr: [0; 4],
            htr: 0xFFF,
            ltr: 0,
            sqr: [0; 3],
            jsqr: 0,
            jdr: [0; 4],
            dr: 0,
            ccr: 0,
            conv: None,
            pos: 0,
            jpos: 0,
            sub: 0,
            regular: false,
            injected: false,
            request: false,
            dma_stopped: false,
        }
    }

    fn update_irq(&self, sys: &System) {
        let on = |ie: u32, f: u32| self.cr1 & (1 << ie) != 0 && self.sr & f != 0;
        sys.p.soc.irq_level(sys, self.irq, self.base, on(5, EOC) || on(6, AWD) || on(7, JEOC) || on(26, OVR));
        sys.p.st.dma_request(sys, Request::Adc1, self.request);
    }

    fn bits(&self) -> u32 {
        12 - 2 * ((self.cr1 >> 24) & 3)
    }

    /// Conversions of the regular sequence. Without SCAN only the first
    /// channel converts.
    fn regular_len(&self) -> usize {
        if self.cr1 & CR1_SCAN == 0 { 1 } else { ((self.sqr[0] >> 20) & 0xF) as usize + 1 }
    }
    fn regular_channel(&self, i: usize) -> u32 {
        let r = [self.sqr[2], self.sqr[1], self.sqr[0]][i / 6];
        (r >> (5 * (i % 6))) & 0x1F
    }
    /// The injected group converts the last JL+1 entries of JSQR.
    fn injected_len(&self) -> usize {
        if self.cr1 & CR1_SCAN == 0 { 1 } else { ((self.jsqr >> 20) & 3) as usize + 1 }
    }
    fn injected_channel(&self, i: usize) -> u32 {
        let first = 3 - ((self.jsqr >> 20) & 3) as usize;
        (self.jsqr >> (5 * (first + i))) & 0x1F
    }

    fn channel(&self, g: Group) -> u32 {
        match g {
            Group::Regular => self.regular_channel(self.pos),
            Group::Injected => self.injected_channel(self.jpos),
        }
    }

    /// End of a conversion of `ch` started at `from`: sampling time plus
    /// one ADC clock per bit (RM0402 §13.5).
    fn conversion_end(&self, sys: &System, ch: u32, from: u64) -> u64 {
        let smp = if ch >= 10 { self.smpr[0] >> (3 * (ch - 10).min(8)) } else { self.smpr[1] >> (3 * ch) } & 7;
        let adc_clocks = [3u64, 15, 28, 56, 84, 112, 144, 480][smp as usize] + self.bits() as u64;
        let div = 2 * (((self.ccr >> 16) & 3) as u64 + 1);
        sys.p.soc.clocks.borrow().cycles_for_ticks(Domain::Pclk2, from, adc_clocks * div)
    }

    /// Voltage at channel `ch` in microvolts.
    fn microvolts(&self, sys: &System, ch: u32) -> u64 {
        let sig = &sys.p.st.sig;
        let sensors = self.ccr & (1 << 23) != 0;
        match ch {
            0..=15 => sig.adc_mv.borrow()[ch as usize] as u64 * 1000,
            17 if sensors => 1_210_000,
            // VBATE wins over the temperature sensor.
            18 if self.ccr & (1 << 22) != 0 => sig.vbat_mv.get() as u64 * 250,
            18 if sensors => (760_000 + (sig.temp_dc.get() as i64 - 250) * 250).max(0) as u64,
            _ => 0,
        }
    }

    fn sample(&self, sys: &System, ch: u32) -> u32 {
        let vref = sys.p.st.sig.vref_mv.get().max(1) as u64 * 1000;
        let raw = (self.microvolts(sys, ch) * 4096 / vref).min(4095) as u32;
        raw >> (12 - self.bits())
    }

    /// Regular data in DR (RM0402 §13.4): 6-bit left alignment works on a
    /// byte.
    fn align(&self, v: u32) -> u32 {
        match (self.cr2 & CR2_ALIGN != 0, self.bits()) {
            (false, _) => v,
            (true, 6) => v << 2,
            (true, b) => v << (16 - b),
        }
    }
    /// Injected data: signed after the offset.
    fn align_injected(&self, v: i32) -> u32 {
        let s = match (self.cr2 & CR2_ALIGN != 0, self.bits()) {
            (false, _) => v,
            (true, 6) => v << 1,
            (true, b) => v << (15 - b),
        };
        s as u32 & 0xFFFF
    }

    fn watchdog(&mut self, g: Group, ch: u32, raw: u32) {
        let on = match g {
            Group::Regular => self.cr1 & (1 << 23) != 0,
            Group::Injected => self.cr1 & (1 << 22) != 0,
        };
        if !on || (self.cr1 & (1 << 9) != 0 && self.cr1 & 0x1F != ch) {
            return;
        }
        let v = raw << (12 - self.bits());
        if v > self.htr || v < self.ltr {
            self.sr |= AWD;
        }
    }

    /// Start the next conversion at `at` if a group wants one.
    fn kick(&mut self, sys: &System, at: u64) {
        if self.conv.is_some() || self.cr2 & CR2_ADON == 0 {
            return;
        }
        let g = if self.injected {
            Group::Injected
        } else if self.regular {
            Group::Regular
        } else {
            return;
        };
        let end = self.conversion_end(sys, self.channel(g), at);
        self.conv = Some((g, end));
        sys.request_resched();
    }

    fn start_regular(&mut self, sys: &System, at: u64) {
        if self.cr2 & CR2_ADON == 0 || self.regular || self.sr & OVR != 0 {
            return;
        }
        self.regular = true;
        self.sr |= STRT;
        self.sub = ((self.cr1 >> 13) & 7) as usize + 1;
        self.kick(sys, at);
    }

    fn start_injected(&mut self, sys: &System, at: u64) {
        if self.cr2 & CR2_ADON == 0 || self.injected {
            return;
        }
        self.injected = true;
        self.sr |= JSTRT;
        if matches!(self.conv, Some((Group::Regular, _))) {
            // The regular conversion is abandoned and starts again after
            // the injected group.
            self.conv = None;
        }
        self.kick(sys, at);
    }

    fn finish_regular(&mut self, sys: &System) {
        let ch = self.regular_channel(self.pos);
        let raw = self.sample(sys, ch);
        self.watchdog(Group::Regular, ch, raw);
        let last = self.pos + 1 >= self.regular_len();
        let detect = self.cr2 & (CR2_DMA | CR2_EOCS) != 0;
        if detect && self.request | (self.cr2 & CR2_DMA == 0 && self.sr & EOC != 0) {
            // The result before was not read: this one is lost and the
            // regular group stops.
            self.sr |= OVR;
            self.regular = false;
            self.pos = 0;
            self.request = false;
            return;
        }
        self.dr = self.align(raw);
        if last || self.cr2 & CR2_EOCS != 0 {
            self.sr |= EOC;
        }
        if self.cr2 & CR2_DMA != 0 {
            let done = &sys.p.st.sig.dma_last;
            let bit = 1 << Request::Adc1 as u8;
            if done.get() & bit != 0 {
                done.set(done.get() & !bit);
                self.dma_stopped = self.cr2 & CR2_DDS == 0;
            }
            if self.dma_stopped {
                // Nobody fetches this one; the next conversion overruns.
                self.request = false;
                self.sr |= EOC;
            } else {
                self.request = true;
            }
        }
        self.pos = if last { 0 } else { self.pos + 1 };
        if self.cr1 & CR1_DISCEN != 0 {
            self.sub -= 1;
            if last || self.sub == 0 {
                self.regular = false;
            }
        } else if last {
            if self.cr1 & CR1_JAUTO != 0 {
                self.injected = true;
                self.sr |= JSTRT;
            }
            self.regular = self.cr2 & CR2_CONT != 0;
        }
    }

    fn finish_injected(&mut self, sys: &System) {
        let ch = self.injected_channel(self.jpos);
        let raw = self.sample(sys, ch);
        self.watchdog(Group::Injected, ch, raw);
        self.jdr[self.jpos] = self.align_injected(raw as i32 - self.jofr[self.jpos] as i32);
        let last = self.jpos + 1 >= self.injected_len();
        self.jpos = if last { 0 } else { self.jpos + 1 };
        if last {
            self.sr |= JEOC;
        }
        if last || self.cr1 & CR1_JDISCEN != 0 {
            self.injected = false;
        }
    }

    fn advance(&mut self, sys: &System, now: u64) {
        while let Some((g, end)) = self.conv {
            if now < end {
                break;
            }
            self.conv = None;
            match g {
                Group::Regular => self.finish_regular(sys),
                Group::Injected => self.finish_injected(sys),
            }
            self.kick(sys, end);
        }
        self.update_irq(sys);
    }

    fn update_interest(&self, sys: &System) {
        let mut bits = 0;
        if self.cr2 & CR2_ADON != 0 {
            if (self.cr2 >> 28) & 3 != 0 {
                bits |= EXTSEL[(self.cr2 >> 24) as usize & 15].interest();
            }
            if (self.cr2 >> 20) & 3 != 0 {
                bits |= JEXTSEL[(self.cr2 >> 16) as usize & 15].interest();
            }
        }
        sys.p.st.sig.listen(self.base, bits);
    }

    fn write_cr2(&mut self, sys: &System, now: u64, v: u32) {
        let old = self.cr2;
        self.cr2 = v & 0x3F7F_0F03;
        if v & CR2_ADON == 0 {
            // Power down: conversions stop.
            self.conv = None;
            self.regular = false;
            self.injected = false;
            self.pos = 0;
            self.jpos = 0;
            self.cr2 &= !CR2_JSWSTART;
        }
        if v & CR2_DMA == 0 {
            self.request = false;
        }
        if v & CR2_DMA != 0 && old & CR2_DMA == 0 {
            self.dma_stopped = false;
            let done = &sys.p.st.sig.dma_last;
            done.set(done.get() & !(1 << Request::Adc1 as u8));
        }
        self.update_interest(sys);
        // The start bits read 0 again as soon as the conversion starts.
        self.cr2 &= !CR2_JSWSTART;
        if v & CR2_ADON != 0 && old & CR2_ADON != 0 {
            if v & CR2_JSWSTART != 0 {
                self.start_injected(sys, now);
            }
            if v & CR2_SWSTART != 0 {
                self.start_regular(sys, now);
            }
        }
    }
}

impl Peripheral for Adc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, crate::soc::Soc::now(sys));
        let v = match offset {
            0x00 => self.sr,
            0x04 => self.cr1,
            0x08 => self.cr2,
            0x0C | 0x10 => self.smpr[(offset as usize - 0x0C) / 4],
            0x14..=0x20 => self.jofr[(offset as usize - 0x14) / 4],
            0x24 => self.htr,
            0x28 => self.ltr,
            0x2C..=0x34 => self.sqr[(offset as usize - 0x2C) / 4],
            0x38 => self.jsqr,
            0x3C..=0x48 => self.jdr[(offset as usize - 0x3C) / 4],
            0x4C => {
                self.sr &= !EOC;
                self.request = false;
                self.dr
            }
            // Common registers: CSR mirrors SR for ADC1; CCR.
            0x300 => self.sr,
            0x304 => self.ccr,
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
            0x00 => self.sr &= v | !0x3F, // rc_w0
            0x04 => {
                self.cr1 = v & 0x07C0_FFFF;
                let disc = v & (CR1_DISCEN | CR1_JDISCEN);
                if disc == CR1_DISCEN | CR1_JDISCEN || (disc != 0 && v & CR1_JAUTO != 0) {
                    // Combinations the manual forbids (§13.3.10, §13.3.11).
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x08 => self.write_cr2(sys, now, v),
            0x0C => self.smpr[0] = v & 0x07FF_FFFF,
            0x10 => self.smpr[1] = v & 0x3FFF_FFFF,
            0x14..=0x20 => self.jofr[(offset as usize - 0x14) / 4] = v & 0xFFF,
            0x24 => self.htr = v & 0xFFF,
            0x28 => self.ltr = v & 0xFFF,
            0x2C..=0x38 => {
                if self.conv.is_some() {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                match offset {
                    0x2C => self.sqr[0] = v & 0x00FF_FFFF,
                    0x38 => self.jsqr = v & 0x003F_FFFF,
                    _ => self.sqr[(offset as usize - 0x2C) / 4] = v & 0x3FFF_FFFF,
                }
            }
            0x3C..=0x4C | 0x300 => {} // read-only
            0x304 => self.ccr = v & 0x00C3_0000,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update_irq(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.conv.map(|c| c.1)
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }

    fn hw_event(&mut self, sys: &System, cycle: u64, ev: HwEvent) {
        self.advance(sys, cycle);
        if EXTSEL[(self.cr2 >> 24) as usize & 15].fires(ev, (self.cr2 >> 28) & 3) {
            self.start_regular(sys, cycle);
        }
        if JEXTSEL[(self.cr2 >> 16) as usize & 15].fires(ev, (self.cr2 >> 20) & 3) && self.cr1 & CR1_JAUTO == 0 {
            self.start_injected(sys, cycle);
        }
        self.update_irq(sys);
    }

    fn shift_time(&mut self, cycles: u64) {
        self.conv = self.conv.map(|(g, t)| (g, t + cycles));
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Adc::new(self.base, self.irq);
        sys.p.st.sig.listen(self.base, 0);
        self.update_irq(sys);
    }
}
