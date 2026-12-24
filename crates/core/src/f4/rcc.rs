//! STM32F4 RCC (RM0402 §6.3): oscillators with start-up delays, PLL,
//! clock switch, bus prescalers, peripheral resets and clock enables.
//!
//! Start-up delays are deterministic constants (a real HSE crystal takes
//! about 1-2 ms, the PLL about 100 us): firmware that waits for a ready flag
//! waits a realistic, reproducible time. Ready flags and interrupts (CIR),
//! the clock security system (`fail_hse` stops the crystal), the timer
//! clock prescaler TIMPRE, the 48 MHz clock, the MCO frequencies and the
//! wake-up from stop are modelled. The LSE is ready at once; spread
//! spectrum is reported.

use super::{Clocks, F4Hub};
use crate::peripherals::Peripheral;
use crate::system::System;

pub const HSI_HZ: u32 = 16_000_000;
const HSI_START_US: u64 = 2;
const HSE_START_US: u64 = 1000;
const PLL_LOCK_US: u64 = 100;
const LSI_START_US: u64 = 40;
const OSC_STOP_US: u64 = 1;

#[derive(Clone, Copy, Debug)]
struct Osc {
    on: bool,
    /// Cycle of the last on/off change.
    at: u64,
    /// Ready at the moment of the last change.
    was_ready: bool,
    start_cycles: u64,
    stop_cycles: u64,
}

impl Osc {
    fn new(on: bool) -> Self {
        Osc { on, at: 0, was_ready: on, start_cycles: 0, stop_cycles: 0 }
    }
    fn ready(&self, now: u64) -> bool {
        if self.on {
            self.was_ready || now >= self.at + self.start_cycles
        } else {
            self.was_ready && now < self.at + self.stop_cycles
        }
    }
    fn ready_at(&self) -> u64 {
        if self.was_ready { self.at } else { self.at + self.start_cycles }
    }
    fn set(&mut self, on: bool, now: u64, start: u64, stop: u64) {
        if on == self.on {
            return;
        }
        self.was_ready = self.ready(now);
        self.on = on;
        self.at = now;
        self.start_cycles = start;
        self.stop_cycles = stop;
    }
}

pub struct Rcc {
    hsi: Osc,
    hse: Osc,
    pll: Osc,
    plli2s: Osc,
    lsi: Osc,
    hsitrim: u32,
    hsebyp: bool,
    csson: bool,
    pllcfgr: u32,
    cfgr: u32,
    sws: u32,
    cir: u32,
    rstr: [u32; 5],
    enr: [u32; 5],
    lpenr: [u32; 5],
    bdcr: u32,
    csr_flags: u32,
    sscgr: u32,
    plli2scfgr: u32,
    dckcfgr: u32,
    ckgatenr: u32,
    dckcfgr2: u32,
    /// Oscillators whose ready flag this start has not raised yet (CIR
    /// flag bits LSI 0, HSI 2, HSE 3, PLL 4, PLLI2S 5).
    starting: u32,
    /// The HSE stopped by itself (`fail_hse`).
    hse_dead: bool,
    /// CSSF keeps the NMI asserted from this cycle on.
    css_at: Option<u64>,
}

/// RSTR/ENR register index: AHB1, AHB2, AHB3, APB1, APB2.
pub const AHB1: usize = 0;
pub const AHB2: usize = 1;
pub const AHB3: usize = 2;
pub const APB1: usize = 3;
pub const APB2: usize = 4;

/// Implemented bits of xxxRSTR, xxxENR and xxxLPENR (RM0402 §6.3.5-§6.3.19).
const RSTR_MASK: [u32; 5] = [0x0060_10FF, 0xC0, 0x3, 0x17E6_C9FF, 0x0117_7933];
const ENR_MASK: [u32; 5] = [0x0060_10FF, 0xC0, 0x3, 0x17E6_CDFF, 0x0117_F933];
const LPENR_MASK: [u32; 5] = [0x0061_90FF, 0xC0, 0x3, 0x17E6_CDFF, 0x0117_F933];

const CIR_CSSF: u32 = 1 << 7;

const CSR_RESET_FLAGS: u32 = 0x0E00_0000; // PORRSTF | PINRSTF | BORRSTF

impl Rcc {
    pub fn new() -> Self {
        Rcc {
            hsi: Osc::new(true),
            hse: Osc::new(false),
            pll: Osc::new(false),
            plli2s: Osc::new(false),
            lsi: Osc::new(false),
            hsitrim: 0x10,
            hsebyp: false,
            csson: false,
            pllcfgr: 0x2400_3010,
            cfgr: 0,
            sws: 0,
            cir: 0,
            rstr: [0; 5],
            // RTCAPBEN and EXTITEN are set out of reset (RM0402 §6.3.12,
            // §6.3.13).
            enr: [0, 0, 0, 0x0000_0400, 0x0000_8000],
            lpenr: [0x0061_90FF, 0x0000_00C0, 0x0000_0003, 0x17E6_CDFF, 0x0117_F933],
            bdcr: 0,
            csr_flags: CSR_RESET_FLAGS,
            sscgr: 0,
            plli2scfgr: 0x2400_3010,
            dckcfgr: 0,
            ckgatenr: 0,
            dckcfgr2: 0,
            starting: 0,
            hse_dead: false,
            css_at: None,
        }
    }

    /// Reset flags after a reset of the given cause (the flags of the
    /// previous run are kept until firmware clears them with RMVF).
    pub fn set_reset_cause(&mut self, flags: u32) {
        self.csr_flags = super::flags_after(self.csr_flags, flags);
    }

    pub fn enr(&self, idx: usize) -> u32 {
        self.enr[idx]
    }

    fn us(sys: &System, hub: &F4Hub, us: u64) -> u64 {
        let _ = sys;
        us * hub.clocks.borrow().current().hclk as u64 / 1_000_000
    }

    fn hse_hz(sys: &System) -> u32 {
        sys.p.f4.hse_hz.get()
    }

    fn pll_out(&self, sys: &System) -> u32 {
        let m = self.pllcfgr & 0x3F;
        let n = (self.pllcfgr >> 6) & 0x1FF;
        let p = 2 * (((self.pllcfgr >> 16) & 3) + 1);
        let src = if self.pllcfgr & (1 << 22) != 0 { Self::hse_hz(sys) } else { HSI_HZ };
        if m < 2 || !(50..=432).contains(&n) {
            return 0;
        }
        ((src as u64 / m as u64) * n as u64 / p as u64) as u32
    }

    /// Output Q or R of a PLL whose configuration register is `cfg`.
    fn pll_tap(&self, sys: &System, cfg: u32, shift: u32, mask: u32) -> u32 {
        let (m, n, d) = (cfg & 0x3F, (cfg >> 6) & 0x1FF, (cfg >> shift) & mask);
        let src = if self.pllcfgr & (1 << 22) != 0 { Self::hse_hz(sys) } else { HSI_HZ };
        if m < 2 || !(50..=432).contains(&n) || d < 2 {
            return 0;
        }
        (src as u64 / m as u64 * n as u64 / d as u64) as u32
    }

    /// The 48 MHz clock (RNG, SDIO, USB) and the MCO outputs.
    fn publish_aux(&self, sys: &System, now: u64) {
        let sig = &sys.p.f4.sig;
        let q = if self.dckcfgr2 & (1 << 27) != 0 {
            if self.plli2s.ready(now) { self.pll_tap(sys, self.plli2scfgr, 24, 0xF) } else { 0 }
        } else if self.pll.ready(now) {
            self.pll_tap(sys, self.pllcfgr, 24, 0xF)
        } else {
            0
        };
        sig.pll48_hz.set(q);
        let pll = if self.pll.ready(now) { self.pll_out(sys) } else { 0 };
        let hse = if self.hse.ready(now) { Self::hse_hz(sys) } else { 0 };
        let one = match (self.cfgr >> 21) & 3 {
            0 => if self.hsi.ready(now) { HSI_HZ } else { 0 },
            1 => if self.bdcr & 1 != 0 { sys.p.f4.lse_hz.get() } else { 0 },
            2 => hse,
            _ => pll,
        };
        let two = match (self.cfgr >> 30) & 3 {
            0 => sys.p.f4.clocks.borrow().current().sysclk,
            1 => if self.plli2s.ready(now) { self.pll_tap(sys, self.plli2scfgr, 28, 7) } else { 0 },
            2 => hse,
            _ => pll,
        };
        let pre = |v: u32| if v < 4 { 1 } else { v - 2 };
        sig.mco_hz.set([one / pre((self.cfgr >> 24) & 7), two / pre((self.cfgr >> 27) & 7)]);
    }

    fn source_ready(&self, sw: u32, now: u64) -> bool {
        match sw {
            0 => self.hsi.ready(now),
            1 => self.hse.ready(now),
            2 => self.pll.ready(now),
            _ => false,
        }
    }

    fn clocks(&self, sys: &System) -> Clocks {
        let sysclk = match self.sws {
            0 => HSI_HZ,
            1 => Self::hse_hz(sys),
            _ => self.pll_out(sys),
        };
        let hpre = (self.cfgr >> 4) & 0xF;
        let ahb = if hpre < 8 { 1 } else { [2, 4, 8, 16, 64, 128, 256, 512][(hpre - 8) as usize] };
        let ppre = |v: u32| if v < 4 { 1 } else { 1 << (v - 3) };
        let p1 = ppre((self.cfgr >> 10) & 7);
        let p2 = ppre((self.cfgr >> 13) & 7);
        let hclk = sysclk / ahb;
        let pclk1 = hclk / p1;
        let pclk2 = hclk / p2;
        // TIMPRE (RM0402 §6.3.24): twice or four times PCLK, at most HCLK.
        let mul = if self.dckcfgr & (1 << 24) != 0 { 4 } else { 2 };
        Clocks { sysclk, hclk, pclk1, pclk2, tim1: hclk.min(pclk1 * mul), tim2: hclk.min(pclk2 * mul) }
    }

    /// Raise the ready flags of oscillators that came up; the interrupt.
    fn update_ready(&mut self, sys: &System, now: u64) {
        if self.starting != 0 {
            let up = [(0, self.lsi.ready(now)), (2, self.hsi.ready(now)), (3, self.hse.ready(now)), (4, self.pll.ready(now)), (5, self.plli2s.ready(now))]
                .iter()
                .fold(0, |a, &(b, r)| if r { a | 1 << b } else { a })
                & self.starting;
            if up != 0 {
                self.starting &= !up;
                self.cir |= up;
                self.publish_aux(sys, now);
            }
        }
        sys.p.f4.irq_level(sys, 5, BASE, self.cir & (self.cir >> 8) & 0x3F != 0);
    }

    fn note_start(&mut self, bit: u32, was: bool, on: bool) {
        if on && !was {
            self.starting |= 1 << bit;
        } else if !on {
            self.starting &= !(1 << bit);
        }
    }

    /// The HSE crystal stops. With the clock security system on, the HSE
    /// is disabled, SYSCLK falls back to the HSI if it came from the HSE,
    /// CSSF raises the NMI and TIM1/TIM8 see a break (RM0402 §6.2.7).
    /// Returns whether the security system acted.
    pub fn fail_hse(&mut self, sys: &System) -> bool {
        let now = F4Hub::now(sys);
        self.update(sys, now);
        if !self.hse.on || !self.hse.ready(now) {
            return false;
        }
        self.hse_dead = true;
        if !self.csson {
            // Without it the part is left without a clock.
            sys.strict_unmodelled(BASE, false);
            return false;
        }
        let from_hse = self.pllcfgr & (1 << 22) != 0;
        self.hse = Osc::new(false);
        self.hsi.set(true, now, 0, 0);
        if from_hse {
            self.pll = Osc::new(false);
            self.plli2s = Osc::new(false);
        }
        if self.sws == 1 || (self.sws == 2 && from_hse) {
            self.cfgr &= !3;
            self.sws = 0;
            self.publish(sys, now);
        }
        self.cir |= CIR_CSSF;
        self.css_at = Some(now);
        self.publish_aux(sys, now);
        sys.p.f4.sig.emit(sys, now, super::signals::HwEvent::ClockFail);
        sys.request_resched();
        true
    }

    /// Complete a pending clock switch whose source has become ready.
    fn update(&mut self, sys: &System, now: u64) {
        let sw = self.cfgr & 3;
        if sw != self.sws && sw != 3 && self.source_ready(sw, now) {
            self.sws = sw;
            self.publish(sys, now);
            self.publish_aux(sys, now);
        }
        self.update_ready(sys, now);
    }

    fn publish(&self, sys: &System, now: u64) {
        let c = self.clocks(sys);
        if c.hclk == 0 {
            sys.strict_unmodelled(0x4002_3808, true);
            return;
        }
        sys.p.f4.clocks.borrow_mut().set(now, c);
        // Every model that scheduled an event in cycles must recompute it.
        sys.request_resched();
    }

    fn cr(&self, now: u64) -> u32 {
        u32::from(self.hsi.on)
            | u32::from(self.hsi.ready(now)) << 1
            | self.hsitrim << 3
            | 0x80 << 8 // HSICAL: factory calibration, any fixed value
            | u32::from(self.hse.on) << 16
            | u32::from(self.hse.ready(now)) << 17
            | u32::from(self.hsebyp) << 18
            | u32::from(self.csson) << 19
            | u32::from(self.pll.on) << 24
            | u32::from(self.pll.ready(now)) << 25
            | u32::from(self.plli2s.on) << 26
            | u32::from(self.plli2s.ready(now)) << 27
    }

    fn write_cr(&mut self, sys: &System, now: u64, v: u32) {
        let hub = &sys.p.f4;
        let (hs, hse, pll, stop) = (
            Self::us(sys, hub, HSI_START_US),
            Self::us(sys, hub, HSE_START_US),
            Self::us(sys, hub, PLL_LOCK_US),
            Self::us(sys, hub, OSC_STOP_US),
        );
        // An oscillator that clocks the system (or the PLL that does)
        // cannot be stopped (RM0402 §6.3.1).
        let hsi_on = v & 1 != 0 || self.sws == 0 || (self.sws == 2 && self.pllcfgr & (1 << 22) == 0);
        let hse_on = v & (1 << 16) != 0 || self.sws == 1 || (self.sws == 2 && self.pllcfgr & (1 << 22) != 0);
        let pll_on = v & (1 << 24) != 0 || self.sws == 2;
        self.update_ready(sys, now);
        let was = [self.hsi.on, self.hse.on, self.pll.on, self.plli2s.on];
        self.hsi.set(hsi_on, now, hs, stop);
        if !self.hse.on && !self.hse.ready(now) {
            self.hsebyp = v & (1 << 18) != 0;
        }
        if hse_on && !self.hse.on && (Self::hse_hz(sys) == 0 || self.hse_dead) {
            // The board has no working HSE: the oscillator never starts.
            self.hse.set(true, now, u64::MAX / 2, stop);
        } else {
            self.hse.set(hse_on, now, if self.hsebyp { hs } else { hse }, stop);
        }
        if pll_on && !self.pll.on {
            let ok = self.pll_out(sys) != 0;
            self.pll.set(true, now, if ok { pll } else { u64::MAX / 2 }, stop);
        } else {
            self.pll.set(pll_on, now, pll, stop);
        }
        self.plli2s.set(v & (1 << 26) != 0, now, pll, stop);
        self.hsitrim = (v >> 3) & 0x1F;
        self.csson = v & (1 << 19) != 0;
        for (i, on) in [self.hsi.on, self.hse.on, self.pll.on, self.plli2s.on].into_iter().enumerate() {
            self.note_start(2 + i as u32, was[i], on);
        }
        self.publish_aux(sys, now);
        self.update(sys, now);
        sys.request_resched();
    }

    /// Next cycle at which a pending clock switch completes.
    fn pending_switch_at(&self) -> Option<u64> {
        let sw = self.cfgr & 3;
        if sw == self.sws || sw == 3 {
            return None;
        }
        let o = match sw { 0 => &self.hsi, 1 => &self.hse, _ => &self.pll };
        if o.on { Some(o.ready_at()) } else { None }
    }
}

impl Default for Rcc {
    fn default() -> Self {
        Self::new()
    }
}

const BASE: u32 = 0x4002_3800;

/// RCC_CSR flags of the resets a board can cause (RM0402 §6.3.21).
pub const CSR_PINRSTF: u32 = 1 << 26;
pub const CSR_SFTRSTF: u32 = 1 << 28;
pub const CSR_IWDGRSTF: u32 = 1 << 29;

impl Rcc {
    /// RTCCLK from RTCEN, RTCSEL and the oscillators (RM0402 §6.2.8).
    fn update_rtc_clock(&self, sys: &System) {
        let hub = &sys.p.f4;
        let hz = if self.bdcr & (1 << 15) == 0 {
            0
        } else {
            match (self.bdcr >> 8) & 3 {
                1 if self.bdcr & 1 != 0 => hub.lse_hz.get(),
                2 if self.lsi.on => 32_000,
                3 => {
                    let pre = (self.cfgr >> 16) & 0x1F;
                    if pre < 2 { 0 } else { Self::hse_hz(sys) / pre }
                }
                _ => 0,
            }
        };
        if hub.rtc_hz.get() != hz {
            // The calendar takes over what the old clock counted.
            sys.p.f4_service(sys, "RTC");
            hub.rtc_hz.set(hz);
        }
    }

    fn mask_index(offset: u32) -> usize {
        match offset & 0xF {
            0x0 => if offset & 0x10 != 0 { AHB1 } else { APB1 },
            0x4 => if offset & 0x10 != 0 { AHB2 } else { APB2 },
            _ => AHB3,
        }
    }
}

impl Peripheral for Rcc {
    /// A system reset: clocks back to the HSI, every gate and reset bit at
    /// its reset value. The backup domain (BDCR) and the reset flags (CSR
    /// bits 24..31, cleared by RMVF or a power-on reset) are kept; the
    /// flags of this reset's cause are added.
    fn system_reset(&mut self, sys: &System) {
        let flags = super::flags_after(self.csr_flags, sys.p.f4.reset_flags.take());
        let bdcr = self.bdcr;
        *self = Rcc::new();
        self.csr_flags = flags;
        self.bdcr = bdcr;
        let now = F4Hub::now(sys);
        self.publish(sys, now);
        self.publish_aux(sys, now);
        self.update_ready(sys, now);
        self.publish_gates(sys);
        // The LSI stops with the reset; an RTC clocked by it stands still.
        self.update_rtc_clock(sys);
    }

    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x04 => Some(self.pllcfgr),
            0x08 => Some((self.cfgr & !0xC) | (self.sws << 2)),
            0x30 => Some(self.enr[AHB1]),
            0x40 => Some(self.enr[APB1]),
            0x44 => Some(self.enr[APB2]),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = F4Hub::now(sys);
        self.update(sys, now);
        match offset {
            0x00 => self.cr(now),
            0x04 => self.pllcfgr,
            0x08 => (self.cfgr & !0xC) | (self.sws << 2),
            0x0C => self.cir,
            0x10 => self.rstr[AHB1],
            0x14 => self.rstr[AHB2],
            0x18 => self.rstr[AHB3],
            0x20 => self.rstr[APB1],
            0x24 => self.rstr[APB2],
            0x30 => self.enr[AHB1],
            0x34 => self.enr[AHB2],
            0x38 => self.enr[AHB3],
            0x40 => self.enr[APB1],
            0x44 => self.enr[APB2],
            0x50 => self.lpenr[AHB1],
            0x54 => self.lpenr[AHB2],
            0x58 => self.lpenr[AHB3],
            0x60 => self.lpenr[APB1],
            0x64 => self.lpenr[APB2],
            0x70 => {
                // LSERDY: the board's crystal (none: never ready).
                let lse = self.bdcr & 1 != 0 && sys.p.f4.lse_hz.get() != 0;
                self.bdcr | u32::from(lse) << 1
            }
            0x74 => u32::from(self.lsi.on) | u32::from(self.lsi.ready(now)) << 1 | self.csr_flags,
            0x80 => self.sscgr,
            0x84 => self.plli2scfgr,
            0x8C => self.dckcfgr,
            0x90 => self.ckgatenr,
            0x94 => self.dckcfgr2,
            _ => {
                sys.strict_unmodelled(BASE + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = F4Hub::now(sys);
        self.update(sys, now);
        match offset {
            0x00 => self.write_cr(sys, now, v),
            0x04 => {
                if self.pll.on || self.plli2s.on {
                    // RM0402 §6.3.2: write only with both PLLs off.
                    sys.strict_unmodelled(BASE + offset, true);
                }
                self.pllcfgr = v & 0x7F43_7FFF;
            }
            0x08 => {
                let old = self.cfgr;
                self.cfgr = v & 0xFF7F_FCF3;
                if old & 3 != v & 3 {
                    sys.request_resched();
                }
                if (old ^ v) & 0xFCF0 != 0 {
                    self.publish(sys, now);
                }
                self.update(sys, now);
                self.publish_aux(sys, now);
                if (old ^ v) & (0x1F << 16) != 0 {
                    self.update_rtc_clock(sys);
                }
            }
            0x0C => {
                // Bits 16-21 and 23 clear the flags 0-5 and 7.
                self.cir = (self.cir & 0xBF & !((v >> 16) & 0xBF)) | (v & 0x3F00);
                if self.cir & CIR_CSSF == 0 {
                    self.css_at = None;
                }
                self.update_ready(sys, now);
                sys.request_resched();
            }
            0x10 | 0x14 | 0x18 | 0x20 | 0x24 => {
                let idx = match offset { 0x10 => AHB1, 0x14 => AHB2, 0x18 => AHB3, 0x20 => APB1, _ => APB2 };
                let v = v & RSTR_MASK[idx];
                let rising = v & !self.rstr[idx];
                self.rstr[idx] = v;
                if rising != 0 {
                    sys.p.f4_reset_gated(sys, idx, rising);
                }
            }
            0x30 | 0x34 | 0x38 | 0x40 | 0x44 => {
                let i = Self::mask_index(offset);
                self.enr[i] = v & ENR_MASK[i];
                self.publish_gates(sys);
            }
            0x50 | 0x54 | 0x58 | 0x60 | 0x64 => {
                let i = Self::mask_index(offset);
                self.lpenr[i] = v & LPENR_MASK[i];
            }
            0x70 => {
                // Backup domain: writable only with PWR_CR.DBP.
                let old_bdcr = self.bdcr;
                if sys.p.f4.backup_writable.get() {
                    if v & (1 << 16) != 0 {
                        // BDRST: the backup domain (LSE, RTC selection,
                        // RTC and backup registers) held at reset values.
                        self.bdcr = 1 << 16;
                        let hub = &sys.p.f4;
                        hub.backup_resets.set(hub.backup_resets.get() + 1);
                    } else {
                        // RTCSEL is write-once until a backup domain reset.
                        let sel = if self.bdcr & (3 << 8) != 0 { self.bdcr & (3 << 8) } else { v & (3 << 8) };
                        self.bdcr = (v & 0x0000_800D) | sel;
                    }
                    if v & !old_bdcr & 1 != 0 && sys.p.f4.lse_hz.get() != 0 {
                        self.cir |= 2; // LSERDYF: ready at once
                    }
                    self.update_rtc_clock(sys);
                    self.update_ready(sys, now);
                }
            }
            0x74 => {
                let stop = Self::us(sys, &sys.p.f4, OSC_STOP_US);
                let start = Self::us(sys, &sys.p.f4, LSI_START_US);
                let was = self.lsi.on;
                self.lsi.set(v & 1 != 0, now, start, stop);
                self.note_start(0, was, self.lsi.on);
                sys.request_resched();
                if v & (1 << 24) != 0 {
                    self.csr_flags = 0;
                }
                self.update_rtc_clock(sys);
            }
            0x80 => {
                self.sscgr = v & 0xCFFF_FFFF;
                if v & (1 << 31) != 0 {
                    // Spread spectrum modulates the PLL output.
                    sys.strict_unmodelled(BASE + offset, true);
                }
            }
            0x84 => self.plli2scfgr = v & 0x7F40_7FFF,
            0x8C => {
                self.dckcfgr = v & 0x9F00_8000;
                self.publish(sys, now);
            }
            0x90 => self.ckgatenr = v & 0xFF,
            0x94 => {
                self.dckcfgr2 = v & 0x18C0_0000;
                self.publish_aux(sys, now);
            }
            _ => sys.strict_unmodelled(BASE + offset, true),
        }
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        let mut t = self.pending_switch_at();
        // Ready interrupts that are enabled; the PLLs always, as others run
        // from the 48 MHz clock they make.
        for (b, o) in [(0, &self.lsi), (2, &self.hsi), (3, &self.hse), (4, &self.pll), (5, &self.plli2s)] {
            if self.starting & (1 << b) != 0 && (b >= 4 || self.cir & (0x100 << b) != 0) {
                t = Some(t.map_or(o.ready_at(), |x| x.min(o.ready_at())));
            }
        }
        if let Some(c) = self.css_at {
            t = Some(t.map_or(c, |x| x.min(c)));
        }
        t
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.update(sys, now);
        if self.css_at.is_some() {
            // The NMI is asserted as long as CSSF stands.
            let mut n = sys.p.nvic.borrow_mut();
            if !n.is_pending(NMI) {
                n.set_intr_pending(NMI);
            }
        }
    }

    fn rcc_fail_hse(&mut self, sys: &System) -> bool {
        self.fail_hse(sys)
    }

    /// Leaving stop mode: the HSI is the system clock, HSE and PLLs are off
    /// (RM0402 §5.3.5).
    fn rcc_wake_from_stop(&mut self, sys: &System) {
        let now = F4Hub::now(sys);
        self.hsi = Osc::new(true);
        self.hse = Osc::new(false);
        self.pll = Osc::new(false);
        self.plli2s = Osc::new(false);
        self.starting = 0;
        self.cfgr &= !3;
        self.sws = 0;
        self.publish(sys, now);
        self.publish_aux(sys, now);
    }

    fn shift_time(&mut self, cycles: u64) {
        for o in [&mut self.hsi, &mut self.hse, &mut self.pll, &mut self.plli2s] {
            o.at += cycles;
        }
    }
}

const NMI: i32 = crate::peripherals::nvic::irq::NMI;

impl Rcc {
    /// Tell the bus which peripherals have no clock.
    fn publish_gates(&self, sys: &System) {
        for (i, e) in self.enr.iter().enumerate() {
            sys.p.chip_gates(F4Hub::now(sys), i as u8, *e);
        }
    }
}
