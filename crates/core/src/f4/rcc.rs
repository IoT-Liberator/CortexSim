//! STM32F4 RCC (RM0402 §6.3): oscillators with start-up delays, PLL,
//! clock switch, bus prescalers, peripheral resets and clock enables.
//!
//! Start-up delays are deterministic constants (a real HSE crystal takes
//! about 1-2 ms, the PLL about 100 us): firmware that waits for a ready flag
//! waits a realistic, reproducible time. Ready interrupts (CIR), clock
//! security, MCO and the backup domain are not modelled: enabling them is
//! reported as an unmodelled feature.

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
}

/// RSTR/ENR register index: AHB1, AHB2, AHB3, APB1, APB2.
pub const AHB1: usize = 0;
pub const AHB2: usize = 1;
pub const AHB3: usize = 2;
pub const APB1: usize = 3;
pub const APB2: usize = 4;

/// (register index, bit) of a peripheral's reset/enable bit (RM0402 §6.3.5-6.3.14).
pub fn gate_of(name: &str) -> Option<(usize, u32)> {
    Some(match name {
        "GPIOA" => (AHB1, 0), "GPIOB" => (AHB1, 1), "GPIOC" => (AHB1, 2), "GPIOD" => (AHB1, 3),
        "GPIOE" => (AHB1, 4), "GPIOF" => (AHB1, 5), "GPIOG" => (AHB1, 6), "GPIOH" => (AHB1, 7),
        "CRC" => (AHB1, 12), "DMA1" => (AHB1, 21), "DMA2" => (AHB1, 22),
        "TIM2" => (APB1, 0), "TIM3" => (APB1, 1), "TIM4" => (APB1, 2), "TIM5" => (APB1, 3),
        "TIM6" => (APB1, 4), "TIM7" => (APB1, 5), "TIM12" => (APB1, 6), "TIM13" => (APB1, 7),
        "TIM14" => (APB1, 8), "WWDG" => (APB1, 11), "SPI2" => (APB1, 14), "SPI3" => (APB1, 15),
        "USART2" => (APB1, 17), "USART3" => (APB1, 18), "I2C1" => (APB1, 21), "I2C2" => (APB1, 22),
        "I2C3" => (APB1, 23), "PWR" => (APB1, 28),
        "TIM1" => (APB2, 0), "TIM8" => (APB2, 1), "USART1" => (APB2, 4), "USART6" => (APB2, 5),
        "ADC1" => (APB2, 8), "SPI1" => (APB2, 12), "SYSCFG" => (APB2, 14), "TIM9" => (APB2, 16),
        "TIM10" => (APB2, 17), "TIM11" => (APB2, 18),
        _ => return None,
    })
}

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
            enr: [0; 5],
            lpenr: [0x0061_90FF, 0x0000_0080, 0x0000_0003, 0x36FE_C9FF, 0x0017_7930],
            bdcr: 0,
            csr_flags: CSR_RESET_FLAGS,
            sscgr: 0,
            plli2scfgr: 0x2400_3000,
            dckcfgr: 0,
            ckgatenr: 0,
            dckcfgr2: 0,
        }
    }

    /// Reset flags after a reset of the given cause (the flags of the
    /// previous run are kept until firmware clears them with RMVF).
    pub fn set_reset_cause(&mut self, flags: u32) {
        self.csr_flags |= flags;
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
        if m < 2 || n < 50 {
            return 0;
        }
        ((src as u64 / m as u64) * n as u64 / p as u64) as u32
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
        Clocks {
            sysclk,
            hclk,
            pclk1,
            pclk2,
            tim1: if p1 == 1 { pclk1 } else { pclk1 * 2 },
            tim2: if p2 == 1 { pclk2 } else { pclk2 * 2 },
        }
    }

    /// Complete a pending clock switch whose source has become ready.
    fn update(&mut self, sys: &System, now: u64) {
        let sw = self.cfgr & 3;
        if sw != self.sws && sw != 3 && self.source_ready(sw, now) {
            self.sws = sw;
            self.publish(sys, now);
        }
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
        self.hsi.set(hsi_on, now, hs, stop);
        if !self.hse.on && !self.hse.ready(now) {
            self.hsebyp = v & (1 << 18) != 0;
        }
        if hse_on && !self.hse.on && Self::hse_hz(sys) == 0 {
            // The board has no HSE: the oscillator never starts.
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
        if self.csson {
            sys.strict_unmodelled(0x4002_3800, true);
        }
        self.update(sys, now);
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
        hub.rtc_hz.set(hz);
    }
}

impl Peripheral for Rcc {
    /// A system reset: clocks back to the HSI, every gate and reset bit at
    /// its reset value. The backup domain (BDCR) and the reset flags (CSR
    /// bits 24..31, cleared by RMVF or a power-on reset) are kept; the
    /// flags of this reset's cause are added.
    fn system_reset(&mut self, sys: &System) {
        let flags = self.csr_flags | sys.p.f4.reset_flags.take();
        let bdcr = self.bdcr;
        *self = Rcc::new();
        self.csr_flags = flags;
        self.bdcr = bdcr;
        self.publish(sys, F4Hub::now(sys));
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
            0x0C => self.cir & 0x3F00,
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
                self.cfgr = v & !0xC;
                if old & 3 != v & 3 {
                    sys.request_resched();
                }
                if (old ^ v) & 0xFCF0 != 0 {
                    self.publish(sys, now);
                }
                self.update(sys, now);
                if v & 0xFF60_0000 != 0 {
                    // MCO outputs.
                    sys.strict_unmodelled(BASE + offset, true);
                }
            }
            0x0C => {
                self.cir = (self.cir & !0x3F00) | (v & 0x3F00);
                if self.cir & 0x3F00 != 0 {
                    sys.strict_unmodelled(BASE + offset, true);
                }
            }
            0x10 | 0x14 | 0x18 | 0x20 | 0x24 => {
                let idx = match offset { 0x10 => AHB1, 0x14 => AHB2, 0x18 => AHB3, 0x20 => APB1, _ => APB2 };
                let rising = v & !self.rstr[idx];
                self.rstr[idx] = v;
                if rising != 0 {
                    sys.p.f4_reset_gated(sys, idx, rising);
                }
            }
            0x30 => self.enr[AHB1] = v,
            0x34 => self.enr[AHB2] = v,
            0x38 => self.enr[AHB3] = v,
            0x40 => self.enr[APB1] = v,
            0x44 => self.enr[APB2] = v,
            0x50 => self.lpenr[AHB1] = v,
            0x54 => self.lpenr[AHB2] = v,
            0x58 => self.lpenr[AHB3] = v,
            0x60 => self.lpenr[APB1] = v,
            0x64 => self.lpenr[APB2] = v,
            0x70 => {
                // Backup domain: writable only with PWR_CR.DBP.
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
                    self.update_rtc_clock(sys);
                }
            }
            0x74 => {
                let stop = Self::us(sys, &sys.p.f4, OSC_STOP_US);
                let start = Self::us(sys, &sys.p.f4, LSI_START_US);
                self.lsi.set(v & 1 != 0, now, start, stop);
                if v & (1 << 24) != 0 {
                    self.csr_flags = 0;
                }
                self.update_rtc_clock(sys);
            }
            0x80 => self.sscgr = v,
            0x84 => self.plli2scfgr = v,
            0x8C => self.dckcfgr = v,
            0x90 => self.ckgatenr = v,
            0x94 => self.dckcfgr2 = v,
            _ => sys.strict_unmodelled(BASE + offset, true),
        }
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.pending_switch_at()
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.update(sys, now);
    }

    fn any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }
}
