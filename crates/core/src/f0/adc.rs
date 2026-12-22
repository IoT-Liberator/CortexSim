//! STM32F0 ADC (RM0360 §12): calibration, enable and stop handshakes, the
//! CHSELR scan in both directions, single, continuous and discontinuous
//! modes, resolutions and alignment, wait and auto-off modes, overrun,
//! analog watchdog, timer triggers, DMA in one-shot and circular mode.
//!
//! Inputs are 12-bit codes the board sets (`F0Hub::adc_in`). Conversion
//! time is the sampling time plus 12.5 ADC clocks at 12 bits, on HSI14 or
//! PCLK/2, /4. The calibration takes 83 ADC clocks and the start-up 1 us
//! (DS9773 ADC characteristics, INFERRED); the calibration factor in DR is
//! unknown and reads 0x40.

use super::{cycle_of, now_ps, ps_at, Req, PS};
use crate::peripherals::Peripheral;
use crate::system::System;

const ADRDY: u32 = 1;
const EOSMP: u32 = 1 << 1;
const EOC: u32 = 1 << 2;
const EOS: u32 = 1 << 3;
const OVR: u32 = 1 << 4;
const AWD: u32 = 1 << 7;

const CAL_CLOCKS: u128 = 83;
const TSTAB_PS: u128 = 1_000_000;

pub struct Adc {
    base: u32,
    irq: u16,
    isr: u32,
    ier: u32,
    cfgr1: u32,
    cfgr2: u32,
    smpr: u32,
    tr: u32,
    chselr: u32,
    ccr: u32,
    dr: u32,
    enabled: bool,
    ready_at: Option<u128>,
    cal_ends: Option<u128>,
    /// ADSTART is set.
    started: bool,
    /// Channels of the sequence still to convert.
    todo: u32,
    /// Channel converting, end of sampling, end of conversion.
    conv: Option<(u8, u128, u128)>,
    /// Hardware trigger armed and waiting.
    armed: bool,
    /// End of the last conversion: earlier triggers were ignored.
    free_at: u128,
}

impl Adc {
    pub fn new(base: u32, irq: u16) -> Self {
        Adc {
            base, irq,
            isr: 0, ier: 0, cfgr1: 0, cfgr2: 0, smpr: 0, tr: 0x0FFF_0000, chselr: 0, ccr: 0, dr: 0,
            enabled: false, ready_at: None, cal_ends: None, started: false, todo: 0, conv: None, armed: false, free_at: 0,
        }
    }

    fn hz(&self, sys: &System) -> u128 {
        let pclk = super::clocks(sys).pclk1 as u128;
        match self.cfgr2 >> 30 {
            0 if sys.p.f4.f0.hsi14.get() || sys.p.f4.f0.hsi14_auto.get() => 14_000_000,
            0 => 0,
            1 => pclk / 2,
            _ => pclk / 4,
        }
    }
    fn has(&self, b: u32) -> bool {
        self.cfgr1 & 1 << b != 0
    }

    fn update(&self, sys: &System) {
        sys.p.f4.irq_level(sys, self.irq, self.base, self.isr & self.ier != 0);
        let ext = self.started && self.cfgr1 >> 10 & 3 != 0;
        sys.p.f4.f0.adc_ext.set(if ext { (self.cfgr1 >> 6 & 7) as u8 + 1 } else { 0 });
        sys.p.f4.f0.dma_level(sys, Req::Adc, self.has(0) && self.isr & EOC != 0);
    }

    fn next_channel(&self) -> u8 {
        (if self.has(2) { 31 - self.todo.leading_zeros() } else { self.todo.trailing_zeros() }) as u8
    }

    fn convert(&mut self, sys: &System, at: u128) {
        let hz = self.hz(sys);
        if self.todo == 0 || hz == 0 {
            sys.strict_unmodelled(self.base + if hz == 0 { 0x10 } else { 0x28 }, true);
            return;
        }
        let ch = self.next_channel();
        // Half ADC clocks.
        let smp = [3u128, 15, 27, 57, 83, 111, 143, 479][self.smpr as usize & 7];
        let sar = 25 - 2 * [0, 1, 3, 5][(self.cfgr1 >> 3 & 3) as usize];
        let sample = at + smp * PS / (2 * hz);
        self.conv = Some((ch, sample, sample + sar as u128 * PS / (2 * hz)));
        sys.request_resched();
    }

    /// A trigger (software or timer) arrived.
    fn trigger(&mut self, sys: &System, at: u128) {
        if self.conv.is_some() {
            return; // ignored during a conversion
        }
        if self.todo == 0 {
            self.todo = self.chselr;
        }
        self.armed = false;
        self.convert(sys, at);
    }

    fn finish(&mut self, sys: &System, ch: u8, at: u128) {
        let code = sys.p.f4.f0.adc_in.borrow()[(ch as usize).min(17)] as u32 & 0xFFF;
        let on = match ch { 16 => self.ccr & 1 << 23 != 0, 17 => self.ccr & 1 << 22 != 0, _ => true };
        if !on {
            // Temperature sensor or reference not enabled.
            sys.strict_unmodelled(self.base + 0x308, false);
        }
        let res = self.cfgr1 >> 3 & 3;
        let v12 = code & !((1 << (2 * res)) - 1);
        let sel = !self.has(22) || self.cfgr1 >> 26 & 31 == ch as u32;
        if self.has(23) && sel && (v12 < self.tr & 0xFFF || v12 > self.tr >> 16 & 0xFFF) {
            self.isr |= AWD;
        }
        let data = v12 >> (2 * res);
        let data = match (self.has(5), res) {
            (false, _) => data,
            (true, 3) => data << 2,
            (true, _) => v12 << 4,
        };
        if self.isr & EOC != 0 {
            self.isr |= OVR;
            if self.has(12) {
                self.dr = data;
            }
        } else {
            self.dr = data;
            self.isr |= EOC;
        }
        self.todo &= !(1 << ch);
        let mut more = self.todo != 0 && !self.has(16);
        if self.todo == 0 {
            self.isr |= EOS;
            if self.has(13) {
                self.todo = self.chselr;
                more = true;
            }
        }
        if more {
            if !self.has(14) {
                self.convert(sys, at);
            }
            // WAIT: the next one starts when DR is read.
        } else if self.cfgr1 >> 10 & 3 != 0 {
            self.armed = true;
        } else {
            self.started = false;
        }
    }

    fn advance(&mut self, sys: &System, now: u128) {
        if self.ready_at.is_some_and(|t| t <= now) && self.hz(sys) != 0 {
            self.ready_at = None;
            self.isr |= ADRDY;
        }
        if self.cal_ends.is_some_and(|t| t <= now) {
            self.cal_ends = None;
            self.dr = 0x40;
        }
        loop {
            match self.conv {
                Some((ch, smp, end)) => {
                    if smp <= now {
                        self.isr |= EOSMP;
                    }
                    if end > now {
                        break;
                    }
                    self.conv = None;
                    self.free_at = end;
                    self.finish(sys, ch, end);
                }
                None => {
                    let trig = {
                        let mut q = sys.p.f4.f0.adc_trig.borrow_mut();
                        if q.is_empty() { None } else { Some(q.remove(0)) }
                    };
                    let Some((cycle, src)) = trig else { break };
                    if self.armed && self.cfgr1 >> 6 & 7 == src as u32 && ps_at(sys, cycle) >= self.free_at {
                        self.trigger(sys, ps_at(sys, cycle));
                    }
                }
            }
        }
    }

    /// WAIT mode: DR was read or EOC cleared, go on.
    fn resume(&mut self, sys: &System, now: u128) {
        if self.started && self.has(14) && self.conv.is_none() && !self.armed && self.todo != 0 && self.isr & EOC == 0 {
            self.convert(sys, now);
        }
    }
}

impl Peripheral for Adc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = now_ps(sys);
        self.advance(sys, now);
        let v = match offset {
            0x00 => self.isr,
            0x04 => self.ier,
            0x08 => u32::from(self.enabled) | u32::from(self.started) << 2 | u32::from(self.cal_ends.is_some()) << 31,
            0x0C => self.cfgr1,
            0x10 => self.cfgr2,
            0x14 => self.smpr,
            0x20 => self.tr,
            0x28 => self.chselr,
            0x40 => {
                self.isr &= !EOC;
                self.resume(sys, now);
                self.dr
            }
            0x308 => self.ccr,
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
        match offset {
            0x00 => {
                self.isr &= !(v & 0x9F);
                self.resume(sys, now);
            }
            0x04 => self.ier = v & 0x9F,
            0x08 => {
                if v & 1 << 31 != 0 {
                    // Calibration needs the ADC off and a clock.
                    bad(self.enabled || self.hz(sys) == 0);
                    if !self.enabled && self.hz(sys) != 0 {
                        self.cal_ends = Some(now + CAL_CLOCKS * PS / self.hz(sys));
                    }
                }
                if v & 1 != 0 && !self.enabled {
                    bad(self.cal_ends.is_some());
                    self.enabled = true;
                    self.ready_at = Some(now + TSTAB_PS);
                }
                if v & 1 << 4 != 0 && self.started {
                    self.started = false;
                    self.armed = false;
                    self.conv = None;
                    self.todo = 0;
                }
                if v & 2 != 0 {
                    bad(!self.enabled || self.started);
                    if !self.started {
                        self.enabled = false;
                        self.ready_at = None;
                        self.isr &= !ADRDY;
                    }
                }
                if v & 4 != 0 && !self.started {
                    let ready = self.enabled && self.ready_at.is_none();
                    bad(!ready && !self.has(15));
                    if ready || self.has(15) {
                        self.started = true;
                        self.todo = self.chselr;
                        sys.p.f4.f0.adc_trig.borrow_mut().clear();
                        if self.cfgr1 >> 10 & 3 == 0 {
                            self.trigger(sys, now);
                        } else {
                            // The rising edge of the timer events is modelled.
                            bad(self.cfgr1 >> 10 & 3 != 1);
                            self.armed = true;
                        }
                    }
                }
            }
            0x0C | 0x14 | 0x20 | 0x28 if self.started => bad(true), // only while stopped
            0x0C => {
                bad(v & 0x033E_0200 != 0 || v & 1 << 31 != 0);
                self.cfgr1 = v & 0x7CC1_FDFF;
            }
            0x10 => {
                bad(self.enabled || v >> 30 == 3 || v & 0x3FFF_FFFF != 0);
                self.cfgr2 = v & 0xC000_0000;
            }
            0x14 => self.smpr = v & 7,
            0x20 => self.tr = v & 0x0FFF_0FFF,
            0x28 => {
                bad(v >> 18 != 0);
                self.chselr = v & 0x3_FFFF;
            }
            0x308 => {
                bad(v & !0x00C0_0000 != 0);
                self.ccr = v & 0x00C0_0000;
            }
            _ => bad(true),
        }
        self.update(sys);
        sys.request_resched();
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        let sampled = self.ier & EOSMP != 0 && self.isr & EOSMP == 0;
        let c = self.conv.map(|(_, s, e)| if sampled { s } else { e });
        let r = if self.hz(sys) != 0 { self.ready_at } else { None };
        let t = [c, r, self.cal_ends].into_iter().flatten().min().map(|t| cycle_of(sys, t));
        if self.armed && self.conv.is_none() {
            let q = sys.p.f4.f0.adc_trig.borrow().first().map(|q| q.0);
            return super::min_event(t, q);
        }
        t
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, ps_at(sys, now));
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.started
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Adc::new(self.base, self.irq);
        self.update(sys);
    }
}

#[cfg(test)]
mod tests {
    use crate::cpu::Memory;
    use crate::f0::testkit::*;
    use crate::mcu::Mcu;

    const A: u32 = 0x4001_2400;

    fn ready() -> Mcu {
        let mut m = clocked();
        w(&m, A + 8, 1 << 31);
        assert_eq!(r(&m, A + 8), 1 << 31);
        run(&mut m, 48);
        assert_eq!(r(&m, A + 8), 0, "83 clocks of 14 MHz passed");
        w(&m, A + 8, 1);
        run(&mut m, 9);
        assert_eq!(r(&m, A) & 1, 1);
        for i in 0..18 {
            m.sys.p.f4.f0.adc_in.borrow_mut()[i] = 0x100 + i as u16;
        }
        m
    }

    #[test]
    fn a_scan_with_overrun_and_the_watchdog() {
        let mut m = ready();
        w(&m, A + 0x28, 1 << 2 | 1 << 5);
        w(&m, A + 0x20, 0x0103 << 16);
        w(&m, A + 0xC, 1 << 23);
        w(&m, A + 8, 4);
        run(&mut m, 9); // (1.5 + 12.5) / 14 MHz = 1 us
        assert_eq!(r(&m, A) & 0x9E, 0x06);
        run(&mut m, 8);
        assert_eq!(r(&m, A) & 0x9E, 0x9E, "channel 5 above the threshold, DR not read");
        assert_eq!(r(&m, A + 0x40), 0x102, "the first result is kept");
        assert_eq!(r(&m, A + 8), 1, "ADSTART cleared");
        assert_clean(&m);
    }

    #[test]
    fn dma_fills_a_buffer_backwards() {
        let mut m = ready();
        w(&m, 0x4002_000C, 3);
        w(&m, 0x4002_0010, A + 0x40);
        w(&m, 0x4002_0014, 0x2000_0100);
        w(&m, 0x4002_0008, 1 << 10 | 1 << 8 | 1 << 7 | 1);
        w(&m, A + 0x28, 7);
        w(&m, A + 0xC, 1 | 1 << 2);
        w(&m, A + 8, 4);
        run(&mut m, 30);
        let got: Vec<_> = (0..3).map(|i| m.mem.read16(0x2000_0100 + 2 * i)).collect();
        assert_eq!(got, [0x102, 0x101, 0x100]);
        assert_eq!(r(&m, A) & 0x1C, 8, "EOS, EOC taken by the DMA, no overrun");
        assert_clean(&m);
    }

    #[test]
    fn starting_a_disabled_adc_is_reported() {
        let m = clocked();
        w(&m, A + 8, 4);
        assert_eq!(errors(&m), [A + 8]);
        w(&m, 0x4002_1034, 4); // HSI14DIS: no clock
        w(&m, A + 8, 1 << 31);
        assert_eq!(errors(&m).len(), 2);
    }
}
