//! Reset and clock unit (UM ch. 5, non-connectivity-line parts):
//! oscillators with start-up times from the datasheet, the PLL with the
//! GD32 multiplier field PLLMF[5:0], prescalers, ADC clock, clock gates,
//! peripheral resets, the backup-domain control register and the reset
//! flags.
//!
//! Reported when used: stabilisation interrupts, the clock monitor, clock
//! outputs, the USB device clock is stored only. Frequencies outside the
//! datasheet limits are reported.

use super::{cycle_at, now_ps, US};
use crate::st::Clocks;
use crate::peripherals::Peripheral;
use crate::system::System;

pub const IRC8M_HZ: u32 = 8_000_000;
pub const IRC48M_HZ: u32 = 48_000_000;
pub const IRC40K_HZ: u32 = 40_000;

/// Start-up times: datasheet tables 4-14 to 4-20 (typical values; the PLL
/// lock time is the maximum, the only figure given).
const IRC8M_START: u128 = 3 * US;
const HXTAL_START: u128 = 1_800 * US;
const PLL_LOCK: u128 = 300 * US;
const IRC40K_START: u128 = 110 * US;
const LXTAL_START: u128 = 1_800_000 * US;
const IRC48M_START: u128 = 5 * US / 2;

/// Register index of the enable/reset registers (`Gate::reg`).
pub const AHB: usize = 0;
pub const APB1: usize = 1;
pub const APB2: usize = 2;
pub const ADDAPB1: usize = 3;

/// Bits that exist in each enable register on the HD line.
const EN_MASK: [u32; 4] = [0x0000_0557, 0x3AFE_C83F, 0x0000_FFFD, 0x0800_0000];

const CTL_PLLEN: u32 = 1 << 24;
/// CFG0 fields that need the PLL off: PLLSEL, PREDV0, PLLMF[5:0].
const CFG0_PLL: u32 = 0x483F_0000;

/// Multiplication factor of the six-bit PLLMF field {CFG0.30, CFG0.27,
/// CFG0.21:18}.
pub fn pll_factor(n: u32) -> u32 {
    match n {
        0..=13 => n + 2,
        14 | 15 => 16,
        16..=62 => n + 1,
        _ => 63,
    }
}

/// (divider, from AHB) of the four-bit ADCPSC field {CFG1.29, CFG0.28,
/// CFG0.15:14}.
pub fn adc_prescaler(n: u32) -> (u32, bool) {
    match n & 0xF {
        0 | 4 => (2, false),
        1 => (4, false),
        2 => (6, false),
        3 | 6 => (8, false),
        5 => (12, false),
        7 => (16, false),
        m => ([5, 6, 10, 20][(m & 3) as usize], true),
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Osc {
    on: bool,
    /// Time the oscillator is stable (u128::MAX: never).
    ready_at: u128,
    /// Its becoming stable was acted on.
    seen: bool,
}

impl Osc {
    fn ready(&self, now: u128) -> bool {
        self.on && now >= self.ready_at
    }
    fn set(&mut self, on: bool, ready_at: u128) {
        if on != self.on {
            *self = Osc { on, ready_at, seen: false };
        }
    }
}

pub struct Rcu {
    base: u32,
    irc8m: Osc,
    hxtal: Osc,
    pll: Osc,
    irc40k: Osc,
    lxtal: Osc,
    irc48m: Osc,
    adj: u32,
    bypass: bool,
    cfg0: u32,
    scss: u32,
    cfg1: u32,
    dsv: u32,
    addctl: u32,
    rst: [u32; 4],
    en: [u32; 4],
    bdctl: u32,
    flags: u32,
}

/// RSTSCK flags (the STM32 RCC_CSR positions).
pub const EPRSTF: u32 = 1 << 26;
pub const PORRSTF: u32 = 1 << 27;
pub const SWRSTF: u32 = 1 << 28;
pub const FWDGTRSTF: u32 = 1 << 29;
pub const WWDGTRSTF: u32 = 1 << 30;

impl Rcu {
    pub fn new(base: u32) -> Self {
        Rcu {
            base,
            irc8m: Osc { on: true, ready_at: 0, seen: true },
            hxtal: Osc::default(),
            pll: Osc::default(),
            irc40k: Osc::default(),
            lxtal: Osc::default(),
            irc48m: Osc::default(),
            adj: 0x10,
            bypass: false,
            cfg0: 0,
            scss: 0,
            cfg1: 0,
            dsv: 0,
            addctl: 0,
            rst: [0; 4],
            en: [0x14, 0, 0, 0],
            bdctl: 0x18,
            flags: EPRSTF | PORRSTF,
        }
    }

    fn report(&self, sys: &System, offset: u32) {
        sys.strict_unmodelled(self.base + offset, true);
    }

    /// PLL input frequency (0: no clock).
    fn pll_in(&self, sys: &System) -> u32 {
        if self.cfg0 & (1 << 16) == 0 {
            return IRC8M_HZ / 2;
        }
        let f = if self.cfg1 & (1 << 30) != 0 { IRC48M_HZ } else { sys.p.f4.hse_hz.get() };
        if self.cfg0 & (1 << 17) != 0 { f / 2 } else { f }
    }

    fn pll_out(&self, sys: &System) -> u64 {
        let n = (self.cfg0 >> 18) & 0xF | (self.cfg0 >> 27 & 1) << 4 | (self.cfg0 >> 30 & 1) << 5;
        self.pll_in(sys) as u64 * pll_factor(n) as u64
    }

    fn pll_source(&self) -> &Osc {
        if self.cfg0 & (1 << 16) == 0 {
            &self.irc8m
        } else if self.cfg1 & (1 << 30) != 0 {
            &self.irc48m
        } else {
            &self.hxtal
        }
    }

    fn clocks(&self, sys: &System) -> Clocks {
        let sysclk = match self.scss {
            0 => IRC8M_HZ,
            1 => sys.p.f4.hse_hz.get(),
            _ => self.pll_out(sys) as u32,
        };
        let h = (self.cfg0 >> 4) & 0xF;
        let ahb = if h < 8 { 1 } else { [2, 4, 8, 16, 64, 128, 256, 512][(h - 8) as usize] };
        let apb = |v: u32| if v & 4 == 0 { 1 } else { 2 << (v & 3) };
        let (p1, p2) = (apb(self.cfg0 >> 8 & 7), apb(self.cfg0 >> 11 & 7));
        let hclk = sysclk / ahb;
        Clocks {
            sysclk,
            hclk,
            pclk1: hclk / p1,
            pclk2: hclk / p2,
            tim1: hclk / p1 * if p1 == 1 { 1 } else { 2 },
            tim2: hclk / p2 * if p2 == 1 { 1 } else { 2 },
        }
    }

    fn publish(&self, sys: &System, offset: u32) {
        let c = self.clocks(sys);
        if c.hclk == 0 || c.hclk > 120_000_000 || c.pclk1 > 60_000_000 {
            // No clock, or outside the datasheet limits (table 4-2).
            self.report(sys, offset);
        }
        if c.hclk == 0 {
            return;
        }
        let (div, ahb) = adc_prescaler((self.cfg0 >> 14 & 3) | (self.cfg0 >> 28 & 1) << 2 | (self.cfg1 >> 29 & 1) << 3);
        sys.p.gd.adc_hz.set(if ahb { c.hclk } else { c.pclk2 } / div);
        sys.p.soc.clocks.borrow_mut().set(crate::soc::Soc::now(sys), c.rates());
        sys.request_resched();
    }

    /// Act on oscillators that have become stable: a pending clock switch,
    /// the RTC and watchdog clocks.
    fn update(&mut self, sys: &System) {
        let now = now_ps(sys);
        for o in [&mut self.irc8m, &mut self.hxtal, &mut self.pll, &mut self.irc40k, &mut self.lxtal, &mut self.irc48m] {
            o.seen |= o.ready(now);
        }
        let scs = self.cfg0 & 3;
        let ready = match scs {
            0 => self.irc8m.ready(now),
            1 => self.hxtal.ready(now),
            2 => self.pll.ready(now),
            _ => false,
        };
        if scs != self.scss && ready {
            self.scss = scs;
            self.publish(sys, 0x04);
        }
        let hub = &sys.p.f4;
        let lsi = self.irc40k.ready(now) || sys.p.gd.fwdgt_on.get();
        sys.p.gd.irc40k.set(lsi);
        let rtc = if self.bdctl & (1 << 15) == 0 {
            0
        } else {
            match self.bdctl >> 8 & 3 {
                1 if self.lxtal.ready(now) => hub.lse_hz.get(),
                2 if lsi => IRC40K_HZ,
                3 if self.hxtal.ready(now) => hub.hse_hz.get() / 128,
                _ => 0,
            }
        };
        if hub.rtc_hz.get() != rtc {
            hub.rtc_hz.set(rtc);
            sys.request_resched();
        }
    }

    fn write_ctl(&mut self, sys: &System, v: u32) {
        if v & 0xFCF0_0004 != 0 || v & (1 << 19) != 0 {
            // Reserved bits; the HXTAL clock monitor.
            self.report(sys, 0x00);
        }
        let now = now_ps(sys);
        // A clock in use by the system cannot be stopped.
        let pll_sys = self.scss == 2;
        let pllsel = self.cfg0 & (1 << 16) != 0;
        let irc8m = v & 1 != 0 || self.scss == 0 || (pll_sys && !pllsel);
        let hxtal = v & (1 << 16) != 0 || self.scss == 1 || (pll_sys && pllsel && self.cfg1 & (1 << 30) == 0);
        if !self.hxtal.on {
            self.bypass = v & (1 << 18) != 0;
        } else if self.bypass != (v & (1 << 18) != 0) {
            // HXTALBPS can only change with HXTALEN clear.
            self.report(sys, 0x00);
        }
        self.irc8m.set(irc8m, now + IRC8M_START);
        let start = if self.bypass { 0 } else { HXTAL_START };
        // No crystal on the board: never stable.
        self.hxtal.set(hxtal, if sys.p.f4.hse_hz.get() == 0 { u128::MAX } else { now + start });
        let pll = v & CTL_PLLEN != 0 || pll_sys;
        if pll && !self.pll.on {
            let (i, o) = (self.pll_in(sys), self.pll_out(sys));
            let src = self.pll_source();
            let locks = src.on && src.ready_at != u128::MAX && i != 0;
            if locks && (!(1_000_000..=25_000_000).contains(&i) || !(16_000_000..=120_000_000).contains(&o)) {
                // Outside the datasheet's PLL limits (table 4-20).
                self.report(sys, 0x00);
            }
            let from = now.max(if locks { src.ready_at } else { 0 });
            self.pll.set(true, if locks { from + PLL_LOCK } else { u128::MAX });
        } else {
            self.pll.set(pll, 0);
        }
        self.adj = v >> 3 & 0x1F;
        self.update(sys);
        sys.request_resched();
    }

    fn write_cfg0(&mut self, sys: &System, v: u32) {
        // Clock outputs, reserved bit 29, SCS = 11.
        if v & 0x2700_0000 != 0 || v & 3 == 3 {
            self.report(sys, 0x04);
        }
        let mut v = v & 0xD8FF_FFF3;
        if self.pll.on && (v ^ self.cfg0) & CFG0_PLL != 0 {
            // The PLL configuration cannot change while it runs.
            self.report(sys, 0x04);
            v = v & !CFG0_PLL | self.cfg0 & CFG0_PLL;
        }
        let old = self.cfg0;
        self.cfg0 = v;
        if (old ^ v) & 0x1000_FFF0 != 0 {
            self.publish(sys, 0x04);
        }
        self.update(sys);
        sys.request_resched();
    }

    fn write_bdctl(&mut self, sys: &System, v: u32) {
        let hub = &sys.p.f4;
        if !hub.backup_writable.get() {
            return; // PMU_CTL.BKPWEN clear: write-protected
        }
        let now = now_ps(sys);
        if v & (1 << 16) != 0 {
            // BKPRST: the backup domain at its reset values.
            self.bdctl = 0x18 | 1 << 16;
            self.lxtal = Osc::default();
            hub.backup_resets.set(hub.backup_resets.get() + 1);
        } else {
            // RTCSRC is write-once until a backup-domain reset.
            let sel = if self.bdctl & 0x300 != 0 { self.bdctl & 0x300 } else { v & 0x300 };
            self.bdctl = v & 0x801D | sel;
            let start = if v & 4 != 0 { 0 } else { LXTAL_START };
            self.lxtal.set(v & 1 != 0, if hub.lse_hz.get() == 0 { u128::MAX } else { now + start });
        }
        self.update(sys);
        sys.request_resched();
    }
}

impl Peripheral for Rcu {
    /// A system reset: IRC8M, every gate closed. The backup domain, LXTAL
    /// and the reset flags are kept; the flags of this cause are added.
    fn system_reset(&mut self, sys: &System) {
        let flags = crate::st::flags_after(self.flags, sys.p.f4.reset_flags.take());
        let (bdctl, lxtal) = (self.bdctl, self.lxtal);
        *self = Rcu::new(self.base);
        self.flags = flags;
        self.bdctl = bdctl;
        self.lxtal = lxtal;
        for (c, v) in sys.p.gd.en.iter().zip(self.en) {
            c.set(v);
        }
        self.publish(sys, 0x04);
        self.update(sys);
    }

    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x04 => Some(self.cfg0 | self.scss << 2),
            0x14 => Some(self.en[AHB]),
            0x18 => Some(self.en[APB2]),
            0x1C => Some(self.en[APB1]),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.update(sys);
        let now = now_ps(sys);
        match offset {
            0x00 => {
                u32::from(self.irc8m.on)
                    | u32::from(self.irc8m.ready(now)) << 1
                    | self.adj << 3
                    // IRC8MCALIB: a factory value, any fixed one.
                    | 0x80 << 8
                    | u32::from(self.hxtal.on) << 16
                    | u32::from(self.hxtal.ready(now)) << 17
                    | u32::from(self.bypass) << 18
                    | u32::from(self.pll.on) << 24
                    | u32::from(self.pll.ready(now)) << 25
            }
            0x04 => self.cfg0 | self.scss << 2,
            // No stabilisation interrupt is modelled; its enables are
            // reported when set.
            0x08 => 0,
            0x0C => self.rst[APB2],
            0x10 => self.rst[APB1],
            0x14 => self.en[AHB],
            0x18 => self.en[APB2],
            0x1C => self.en[APB1],
            0x20 => self.bdctl | u32::from(self.lxtal.ready(now)) << 1,
            0x24 => {
                u32::from(self.irc40k.on) | u32::from(self.irc40k.ready(now) || sys.p.gd.fwdgt_on.get()) << 1 | self.flags
            }
            0x2C => self.cfg1,
            0x34 => self.dsv,
            0xC0 => self.addctl | u32::from(self.irc48m.on) << 16 | u32::from(self.irc48m.ready(now)) << 17 | 0x80 << 24,
            0xE0 => self.rst[ADDAPB1],
            0xE4 => self.en[ADDAPB1],
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.update(sys);
        match offset {
            0x00 => self.write_ctl(sys, v),
            0x04 => self.write_cfg0(sys, v),
            0x08 => {
                // Clearing flags is harmless; enabling an interrupt is not.
                if v & !0x009F_0000 != 0 {
                    self.report(sys, offset);
                }
            }
            0x0C | 0x10 | 0xE0 => {
                let i = match offset { 0x0C => APB2, 0x10 => APB1, _ => ADDAPB1 };
                if v & !EN_MASK[i] != 0 {
                    self.report(sys, offset);
                }
                let v = v & EN_MASK[i];
                let rising = v & !self.rst[i];
                self.rst[i] = v;
                if rising != 0 {
                    sys.p.f4_reset_gated(sys, i, rising);
                }
            }
            0x14 | 0x18 | 0x1C | 0xE4 => {
                let i = match offset { 0x14 => AHB, 0x18 => APB2, 0x1C => APB1, _ => ADDAPB1 };
                if v & !EN_MASK[i] != 0 {
                    self.report(sys, offset);
                }
                let v = v & EN_MASK[i];
                let falling = self.en[i] & !v;
                if falling != 0 && sys.p.gated_running(sys, i, falling) {
                    // Stopping the clock of a running block freezes it.
                    self.report(sys, offset);
                }
                self.en[i] = v;
                sys.p.gd.en[i].set(v);
            }
            0x20 => self.write_bdctl(sys, v),
            0x24 => {
                if v & 0x00FF_FFFC != 0 {
                    self.report(sys, offset);
                }
                self.irc40k.set(v & 1 != 0, now_ps(sys) + IRC40K_START);
                if v & (1 << 24) != 0 {
                    self.flags = 0;
                }
                self.update(sys);
                sys.request_resched();
            }
            0x2C => {
                if v & !0x6000_0000 != 0 || (self.pll.on && (v ^ self.cfg1) & (1 << 30) != 0) {
                    self.report(sys, offset);
                }
                self.cfg1 = v & 0x6000_0000;
                self.publish(sys, offset);
            }
            0x34 => {
                if v & !7 != 0 {
                    self.report(sys, offset);
                }
                self.dsv = v & 7;
            }
            0xC0 => {
                if v & 0x00FC_FFFE != 0 {
                    self.report(sys, offset);
                }
                self.addctl = v & 1;
                self.irc48m.set(v & (1 << 16) != 0, now_ps(sys) + IRC48M_START);
                sys.request_resched();
            }
            _ => self.report(sys, offset),
        }
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        [&self.irc8m, &self.hxtal, &self.pll, &self.irc40k, &self.lxtal, &self.irc48m]
            .iter()
            .filter(|o| o.on && !o.seen && o.ready_at != u128::MAX)
            .map(|o| cycle_at(sys, o.ready_at))
            .min()
    }

    fn service(&mut self, sys: &System, _now: u64) {
        self.update(sys);
    }
}
