//! STM32F0 RCC (RM0360 §7.4): HSI 8 MHz, HSI14, HSE, LSE, LSI, the PLL
//! with its input divider, bus prescalers, kernel clock selection, clock
//! gates, peripheral resets, ready interrupts and the reset flags.
//!
//! Start-up times are fixed typical values (DS9773 tables, INFERRED), so
//! a firmware waiting for a ready flag waits a reproducible time. The HSE
//! and LSE exist when the board sets `F4Hub::hse_hz` / `lse_hz`; without a
//! crystal the ready flag never comes. The clock security system can be
//! enabled but the HSE never fails here. MCO is reported.
//!
//! Reported as firmware errors: a system clock above 48 MHz, HCLK above
//! 24 MHz without a flash wait state (RM0360 §3.5.1), PLL settings changed
//! while the PLL runs, turning a clock gate off under a running model.

use super::{now_ps, F4Hub, LSI_HZ};
use crate::f4::Clocks;
use crate::peripherals::Peripheral;
use crate::system::System;

pub const AHB: usize = 0;
pub const APB2: usize = 1;
pub const APB1: usize = 2;
/// AHBENR resets with SRAM and FLITF clocks on (§7.4.6).
pub const ENR_RESET: [u32; 3] = [0x14, 0, 0];

pub const HSI_HZ: u32 = 8_000_000;
pub const RESET_CLOCKS: Clocks =
    Clocks { sysclk: HSI_HZ, hclk: HSI_HZ, pclk1: HSI_HZ, pclk2: HSI_HZ, tim1: HSI_HZ, tim2: HSI_HZ };

pub const CSR_OBLRSTF: u32 = 1 << 25;
pub const CSR_PINRSTF: u32 = 1 << 26;
pub const CSR_PORRSTF: u32 = 1 << 27;
const CSR_V18PWRRSTF: u32 = 1 << 23;
pub const CSR_SFTRSTF: u32 = 1 << 28;
pub const CSR_IWDGRSTF: u32 = 1 << 29;
pub const CSR_WWDGRSTF: u32 = 1 << 30;

/// Bits that exist in AHBENR, APB2ENR, APB1ENR on the F030x8.
const ENR_MASK: [u32; 3] = [0x005E_0055, 0x0047_5A01, 0x1062_4912];
const RSTR_MASK: [u32; 3] = [0x005E_0000, 0x0047_5A01, 0x1062_4912];

const US: u128 = 1_000_000;

#[derive(Clone, Copy)]
struct Osc {
    on: bool,
    ready_at: u128,
    /// The ready flag was seen (interrupt raised).
    seen: bool,
}
impl Osc {
    const OFF: Osc = Osc { on: false, ready_at: 0, seen: false };
    fn set(&mut self, on: bool, now: u128, start_us: u128) {
        if on && !self.on {
            *self = Osc { on, ready_at: now + start_us * US, seen: false };
        } else if !on {
            *self = Osc::OFF;
        }
    }
    fn ready(&self, now: u128) -> bool {
        self.on && now >= self.ready_at
    }
}

// Index = bit of the ready flag in CIR.
const LSI: usize = 0;
const LSE: usize = 1;
const HSI: usize = 2;
const HSE: usize = 3;
const PLL: usize = 4;
const HSI14: usize = 5;
const START_US: [u128; 6] = [85, 2_000_000, 2, 2_000, 200, 2];

pub struct Rcc {
    base: u32,
    irq: u16,
    osc: [Osc; 6],
    trim: u32,
    hsebyp: bool,
    csson: bool,
    cfgr: u32,
    cfgr2: u32,
    cfgr3: u32,
    cr2: u32,
    sws: u32,
    cir_ie: u32,
    cir_f: u32,
    rstr: [u32; 3],
    enr: [u32; 3],
    bdcr: u32,
    flags: u32,
}

impl Rcc {
    pub fn new(base: u32, irq: u16) -> Self {
        let mut osc = [Osc::OFF; 6];
        osc[HSI] = Osc { on: true, ready_at: 0, seen: true };
        Rcc {
            base,
            irq,
            osc,
            trim: 16,
            hsebyp: false,
            csson: false,
            cfgr: 0,
            cfgr2: 0,
            cfgr3: 0,
            cr2: 16 << 3,
            sws: 0,
            cir_ie: 0,
            cir_f: 0,
            rstr: [0; 3],
            enr: ENR_RESET,
            bdcr: 3 << 3,
            // Power-on: PORRSTF and PINRSTF, V18PWRRSTF.
            flags: CSR_PORRSTF | CSR_PINRSTF | CSR_V18PWRRSTF,
        }
    }

    fn hse_hz(sys: &System) -> u32 {
        sys.p.f4.hse_hz.get()
    }

    fn pll_hz(&self, sys: &System) -> u32 {
        let src = if self.cfgr & 1 << 16 != 0 { Self::hse_hz(sys) / ((self.cfgr2 & 15) + 1) } else { HSI_HZ / 2 };
        let mul = ((self.cfgr >> 18 & 15) + 2).min(16);
        src * mul
    }

    fn sys_hz(&self, sys: &System, sw: u32) -> u32 {
        match sw {
            1 => Self::hse_hz(sys),
            2 => self.pll_hz(sys),
            _ => HSI_HZ,
        }
    }

    fn ready(&self, sys: &System, i: usize, now: u128) -> bool {
        let exists = match i {
            HSE => Self::hse_hz(sys) != 0,
            LSE => sys.p.f4.lse_hz.get() != 0,
            _ => true,
        };
        exists && self.osc[i].ready(now)
    }

    /// Follow oscillators and the clock switch to `now`, publish the tree.
    fn update(&mut self, sys: &System, now: u128) {
        for i in 0..6 {
            if !self.osc[i].seen && self.ready(sys, i, now) {
                self.osc[i].seen = true;
                self.cir_f |= self.cir_ie & 1 << i;
            }
        }
        let sw = self.cfgr & 3;
        let src = [HSI, HSE, PLL];
        if sw != self.sws && sw < 3 && self.ready(sys, src[sw as usize], now) {
            self.sws = sw;
        }
        self.publish(sys, now);
        sys.p.f4.irq_level(sys, self.irq, self.base, self.cir_f != 0);
    }

    fn publish(&self, sys: &System, now: u128) {
        let hub = &sys.p.f4;
        let sysclk = self.sys_hz(sys, self.sws).max(1);
        let h = self.cfgr >> 4 & 15;
        let hclk = sysclk >> if h < 8 { 0 } else { [1, 2, 3, 4, 6, 7, 8, 9][h as usize - 8] };
        let p = self.cfgr >> 8 & 7;
        let pshift = if p < 4 { 0 } else { p - 3 };
        let pclk = hclk >> pshift;
        let tim = if pshift == 0 { pclk } else { pclk * 2 };
        let new = Clocks { sysclk, hclk, pclk1: pclk, pclk2: pclk, tim1: tim, tim2: tim };
        let old = hub.clocks.borrow().current();
        if new != old {
            hub.clocks.borrow_mut().set(F4Hub::now(sys), new);
            sys.request_resched();
            if sysclk > 48_000_000 || (hclk > 24_000_000 && hub.f0.latency.get() == 0) {
                sys.strict_unmodelled(self.base + 4, true);
            }
        }
        let f0 = &hub.f0;
        let on = |i| self.ready(sys, i, now);
        let hsi = if on(HSI) { HSI_HZ } else { 0 };
        f0.usart1_hz.set(match self.cfgr3 & 3 {
            0 => pclk,
            1 => sysclk,
            2 => if on(LSE) { hub.lse_hz.get() } else { 0 },
            _ => hsi,
        });
        f0.i2c1_hz.set(if self.cfgr3 & 1 << 4 != 0 { sysclk } else { hsi });
        f0.hsi14.set(on(HSI14));
        f0.hsi14_auto.set(self.cr2 & 4 == 0);
        f0.enr.set(self.enr);
        hub.set_rtc_hz(sys, match (self.bdcr >> 15 & 1, self.bdcr >> 8 & 3) {
            (1, 1) if on(LSE) => hub.lse_hz.get(),
            (1, 2) if on(LSI) => LSI_HZ,
            (1, 3) if on(HSE) => Self::hse_hz(sys) / 32,
            _ => 0,
        });
    }

    fn write_enr(&mut self, sys: &System, i: usize, offset: u32, v: u32) {
        if v & !ENR_MASK[i] != 0 {
            sys.strict_unmodelled(self.base + offset, true);
        }
        let v = v & ENR_MASK[i];
        if sys.p.f0_gate_stops(i, self.enr[i] & !v) {
            // A stopped clock would freeze the peripheral; the models run on.
            sys.strict_unmodelled(self.base + offset, true);
        }
        self.enr[i] = v;
    }

    fn write_rstr(&mut self, sys: &System, i: usize, offset: u32, v: u32) {
        if v & !RSTR_MASK[i] != 0 {
            sys.strict_unmodelled(self.base + offset, true);
        }
        let v = v & RSTR_MASK[i];
        let rising = v & !self.rstr[i];
        self.rstr[i] = v;
        if rising != 0 {
            sys.p.f4_reset_gated(sys, i, rising);
            sys.request_resched();
        }
    }
}

impl Peripheral for Rcc {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x04 => Some(self.cfgr | self.sws << 2),
            0x14 => Some(self.enr[AHB]),
            0x18 => Some(self.enr[APB2]),
            0x1C => Some(self.enr[APB1]),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = now_ps(sys);
        self.update(sys, now);
        let on = |i: usize| u32::from(self.osc[i].on);
        let rdy = |i: usize| u32::from(self.ready(sys, i, now));
        match offset {
            // HSICAL is a factory value; the reset value of the manual
            // leaves it open, 0 here.
            0x00 => {
                on(HSI) | rdy(HSI) << 1 | self.trim << 3 | on(HSE) << 16 | rdy(HSE) << 17
                    | u32::from(self.hsebyp) << 18 | u32::from(self.csson) << 19 | on(PLL) << 24 | rdy(PLL) << 25
            }
            0x04 => self.cfgr | self.sws << 2 | (self.cfgr2 & 1) << 17,
            0x08 => self.cir_f | self.cir_ie << 8,
            0x0C => self.rstr[APB2],
            0x10 => self.rstr[APB1],
            0x14 => self.enr[AHB],
            0x18 => self.enr[APB2],
            0x1C => self.enr[APB1],
            0x20 => self.bdcr | on(LSE) | rdy(LSE) << 1,
            0x24 => on(LSI) | rdy(LSI) << 1 | self.flags,
            0x28 => self.rstr[AHB],
            0x2C => self.cfgr2,
            0x30 => self.cfgr3,
            0x34 => self.cr2 | on(HSI14) | rdy(HSI14) << 1,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = now_ps(sys);
        self.update(sys, now);
        let bad = |c: bool| {
            if c {
                sys.strict_unmodelled(self.base + offset, true);
            }
        };
        match offset {
            0x00 => {
                self.trim = v >> 3 & 31;
                // HSI and HSE and the PLL cannot stop while they feed SYSCLK.
                let pll_src_hse = self.cfgr & 1 << 16 != 0;
                let uses = |i: usize| match i {
                    HSI => self.sws == 0 || (self.sws == 2 && !pll_src_hse),
                    HSE => self.sws == 1 || (self.sws == 2 && pll_src_hse),
                    _ => self.sws == 2,
                };
                let want = [(HSI, v & 1 != 0 || uses(HSI)), (HSE, v & 1 << 16 != 0 || uses(HSE)), (PLL, v & 1 << 24 != 0 || uses(PLL))];
                if !self.osc[HSE].on {
                    self.hsebyp = v & 1 << 18 != 0;
                }
                self.csson |= v & 1 << 19 != 0;
                for (i, w) in want {
                    let us = if i == HSE && self.hsebyp { 1 } else { START_US[i] };
                    self.osc[i].set(w, now, us);
                }
            }
            0x04 => {
                bad(v & 0x0F00_0000 != 0 || v & 0xF000_8000 != 0); // MCO, bits absent on x8
                let mut keep = 0x003D_0000 & if self.osc[PLL].on { !0 } else { 0 };
                bad(keep & (v ^ self.cfgr) != 0);
                keep |= !0x003D_07F3;
                self.cfgr = self.cfgr & keep & 0x003D_07F3 | v & !keep;
                if !self.osc[PLL].on {
                    // CFGR bit 17 is CFGR2 PREDIV bit 0.
                    self.cfgr2 = self.cfgr2 & !1 | v >> 17 & 1;
                }
                bad(v & 3 == 3);
            }
            0x08 => {
                self.cir_ie = v >> 8 & 0x3F;
                self.cir_f &= !(v >> 16 & 0x3F);
                bad(v & 0xC000 != 0);
            }
            0x0C => self.write_rstr(sys, APB2, offset, v),
            0x10 => self.write_rstr(sys, APB1, offset, v),
            0x14 => self.write_enr(sys, AHB, offset, v),
            0x18 => self.write_enr(sys, APB2, offset, v),
            0x1C => self.write_enr(sys, APB1, offset, v),
            0x20 => {
                if !sys.p.f4.backup_writable.get() {
                    return; // PWR_CR.DBP clear
                }
                if v & 1 << 16 != 0 {
                    self.bdcr = 1 << 16;
                    self.osc[LSE] = Osc::OFF;
                    sys.p.f4.backup_resets.set(sys.p.f4.backup_resets.get() + 1);
                } else {
                    // RTCSEL can be set once until a backup domain reset.
                    let sel = if self.bdcr & 0x300 != 0 { self.bdcr & 0x300 } else { v & 0x300 };
                    self.bdcr = sel | v & 0x801C;
                    self.osc[LSE].set(v & 1 != 0, now, START_US[LSE]);
                }
            }
            0x24 => {
                self.osc[LSI].set(v & 1 != 0, now, START_US[LSI]);
                if v & 1 << 24 != 0 {
                    self.flags = 0; // RMVF, V18PWRRSTF included
                }
            }
            0x28 => self.write_rstr(sys, AHB, offset, v),
            0x2C => {
                bad(self.osc[PLL].on && (v ^ self.cfgr2) & 15 != 0);
                if !self.osc[PLL].on {
                    self.cfgr2 = v & 15;
                }
            }
            0x30 => {
                bad(v & !0x13 != 0);
                self.cfgr3 = v & 0x13;
            }
            0x34 => {
                self.cr2 = v & 0xFC;
                self.osc[HSI14].set(v & 1 != 0, now, START_US[HSI14]);
            }
            _ => bad(true),
        }
        self.update(sys, now);
        sys.request_resched();
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        (0..6)
            .filter(|&i| self.osc[i].on && !self.osc[i].seen)
            .filter(|&i| !(i == HSE && Self::hse_hz(sys) == 0 || i == LSE && sys.p.f4.lse_hz.get() == 0))
            .map(|i| super::cycle_of(sys, self.osc[i].ready_at))
            .min()
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.update(sys, super::ps_at(sys, now));
    }

    /// The backup domain (BDCR) and the CSR flags survive; PINRSTF is set
    /// by every reset because the part drives NRST low (§7.1.1).
    fn system_reset(&mut self, sys: &System) {
        let n = Rcc::new(self.base, self.irq);
        let mut new = sys.p.f4.reset_flags.take() | CSR_PINRSTF;
        if new & CSR_PORRSTF != 0 {
            new |= CSR_V18PWRRSTF;
        }
        let flags = crate::f4::flags_after(self.flags, new);
        let (bdcr, lse) = (self.bdcr, self.osc[LSE]);
        *self = Rcc { flags, bdcr, ..n };
        self.osc[LSE] = lse;
        sys.p.f4.irq_level(sys, self.irq, self.base, false);
        self.publish(sys, now_ps(sys));
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;

    const RCC: u32 = 0x4002_1000;

    #[test]
    fn reset_values_and_the_pll_at_48_mhz() {
        let mut m = chip();
        assert_eq!(r(&m, RCC), 0x83);
        assert_eq!(r(&m, RCC + 0x14), 0x14);
        assert_eq!(r(&m, RCC + 0x34) & 0xFF, 0x80);
        assert_eq!(r(&m, RCC + 0x24), 0x0C80_0000);
        // One wait state, PLL = HSI/2 x 12.
        w(&m, 0x4002_2000, 0x11);
        w(&m, RCC + 4, 10 << 18);
        w(&m, RCC, 0x0100_0083);
        assert_eq!(r(&m, RCC) >> 25 & 1, 0, "not locked yet");
        run(&mut m, 1600 + 8);
        assert_eq!(r(&m, RCC) >> 25 & 1, 1, "locked after 200 us");
        w(&m, RCC + 4, 10 << 18 | 2 | 4 << 8);
        assert_eq!(r(&m, RCC + 4) & 0xC, 8);
        let c = m.sys.p.f4.clocks.borrow().current();
        assert_eq!((c.sysclk, c.hclk, c.pclk1, c.tim1), (48_000_000, 48_000_000, 24_000_000, 48_000_000));
        assert_clean(&m);
    }

    #[test]
    fn the_hse_needs_a_crystal_and_goes_through_prediv() {
        let mut m = chip();
        w(&m, RCC, 1 << 16 | 0x83);
        run(&mut m, 100_000);
        assert_eq!(r(&m, RCC) >> 17 & 1, 0);
        let mut m = chip();
        m.sys.p.f4.hse_hz.set(16_000_000);
        w(&m, 0x4002_2000, 1);
        w(&m, RCC, 1 << 16 | 0x83);
        w(&m, RCC + 0x2C, 1);
        w(&m, RCC + 4, 1 << 16 | 1 << 17 | 4 << 18); // HSE/2 x 6
        run(&mut m, 20_000);
        assert_eq!(r(&m, RCC) >> 17 & 1, 1);
        w(&m, RCC, 1 << 24 | 1 << 16 | 0x83);
        w(&m, RCC + 4, 1 << 16 | 1 << 17 | 4 << 18 | 2);
        run(&mut m, 2_000);
        assert_eq!(m.sys.p.f4.clocks.borrow().current().hclk, 48_000_000);
        assert_clean(&m);
    }

    #[test]
    fn misuse_is_reported() {
        // 48 MHz without a wait state.
        let mut m = chip();
        w(&m, RCC + 4, 10 << 18);
        w(&m, RCC, 0x0100_0083);
        run(&mut m, 2_000);
        w(&m, RCC + 4, 10 << 18 | 2);
        assert_eq!(errors(&m), [RCC + 4]);
        // PLL factor changed while it runs: ignored.
        w(&m, RCC + 4, 2 << 18 | 2);
        assert_eq!(r(&m, RCC + 4) >> 18 & 15, 10);
        assert_eq!(errors(&m).len(), 2);
        // A peripheral without its clock reads 0 and drops writes.
        w(&m, 0x4000_042C, 5);
        assert_eq!(r(&m, 0x4000_042C), 0);
        assert_eq!(errors(&m)[2..], [0x4000_042C, 0x4000_042C]);
    }

    #[test]
    fn a_ready_interrupt_and_a_peripheral_reset() {
        let mut m = chip();
        w(&m, RCC + 8, 1 << 8);
        w(&m, RCC + 0x24, 1);
        run(&mut m, 8 * 85 + 8);
        assert!(pending(&m, 4));
        assert_eq!(r(&m, RCC + 8) & 1, 1);
        w(&m, RCC + 8, 1 << 16);
        assert!(!pending(&m, 4));
        w(&m, RCC + 0x1C, 1 << 1);
        w(&m, 0x4000_042C, 77);
        w(&m, RCC + 0x10, 1 << 1);
        w(&m, RCC + 0x10, 0);
        assert_eq!(r(&m, 0x4000_042C), 0xFFFF);
        assert_clean(&m);
    }

    #[test]
    fn a_byte_write_changes_its_lane_only() {
        let m = chip();
        w(&m, RCC + 0x14, 0x14);
        m.sys.p.write(&m.sys, RCC + 0x16, 1, 0x06); // GPIOA, GPIOB
        assert_eq!(r(&m, RCC + 0x14), 0x0006_0014);
        assert_clean(&m);
    }
}
