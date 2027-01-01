//! The small STM32F0 peripherals: IWDG with window (RM0360 §19), WWDG
//! (§20), PWR (§6), CRC (§5), and the RTC (§21, the F4 model with the
//! registers the F030x8 lacks reported). DBGMCU is the F4 one.

use super::{cycle_of, now_ps, ps_at, LSI_HZ, PS};
use crate::peripherals::Peripheral;
use crate::system::System;

pub use crate::st::dbgmcu::Dbgmcu;

/// Independent watchdog on the LSI (nominal 40 kHz). It starts the LSI by
/// itself. Register updates raise their flag in SR for five LSI periods.
pub struct Iwdg {
    base: u32,
    unlocked: bool,
    pr: u32,
    rlr: u32,
    winr: u32,
    /// End of the PVU, RVU, WVU flags.
    upd: [u128; 3],
    /// Time of the last reload, once started.
    since: Option<u128>,
}

impl Iwdg {
    pub fn new(base: u32) -> Self {
        Iwdg { base, unlocked: false, pr: 0, rlr: 0xFFF, winr: 0xFFF, upd: [0; 3], since: None }
    }
    fn period(&self) -> u128 {
        (4u128 << self.pr.min(6)) * PS / LSI_HZ as u128
    }
    fn expires(&self) -> Option<u128> {
        self.since.map(|s| s + (self.rlr as u128 + 1) * self.period())
    }
    fn reload(&mut self, sys: &System, now: u128) {
        self.since = Some(now);
        sys.request_resched();
    }
    fn set(&mut self, sys: &System, i: usize, now: u128) -> bool {
        if !self.unlocked {
            return false;
        }
        if now < self.upd[i] {
            // Changed again before the last update finished.
            sys.strict_unmodelled(self.base + [4, 8, 0x10][i], true);
        }
        self.upd[i] = now + 5 * PS / LSI_HZ as u128;
        true
    }
}

impl Peripheral for Iwdg {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = now_ps(sys);
        match offset {
            0x00 => 0,
            0x04 => self.pr,
            0x08 => self.rlr,
            0x0C => (0..3).fold(0, |v, i| v | u32::from(now < self.upd[i]) << i),
            0x10 => self.winr,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = now_ps(sys);
        match offset {
            0x00 => {
                self.unlocked = v & 0xFFFF == 0x5555;
                match (v & 0xFFFF, self.since) {
                    (0xAAAA, Some(s)) => {
                        let cnt = (self.rlr as u128).saturating_sub((now - s) / self.period());
                        if cnt > self.winr as u128 {
                            // Refreshed before the window opened.
                            sys.p.soc.reset_request.set(Some("IWDG"));
                            sys.request_resched();
                        }
                        self.reload(sys, now);
                    }
                    (0xCCCC, None) => self.reload(sys, now),
                    _ => {}
                }
            }
            0x04 => {
                if self.set(sys, 0, now) {
                    self.pr = v & 7;
                    sys.request_resched();
                }
            }
            0x08 => {
                if self.set(sys, 1, now) {
                    self.rlr = v & 0xFFF;
                    sys.request_resched();
                }
            }
            0x10 => {
                if self.set(sys, 2, now) {
                    self.winr = v & 0xFFF;
                    // A window write reloads the counter (§19.3.2).
                    if self.since.is_some() {
                        self.reload(sys, now);
                    }
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.expires().map(|t| cycle_of(sys, t))
    }
    fn service(&mut self, sys: &System, now: u64) {
        if self.expires().is_some_and(|t| ps_at(sys, now) >= t) {
            sys.p.soc.reset_request.set(Some("IWDG"));
            self.since = None;
        }
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Iwdg::new(self.base);
        sys.request_resched();
    }
}

/// Window watchdog: a 7-bit down counter on PCLK/4096 with prescaler.
pub struct Wwdg {
    base: u32,
    irq: u16,
    active: bool,
    cfr: u32,
    ewif: bool,
    /// Counter value at `since`.
    t: u32,
    since: u128,
    warned: bool,
}

impl Wwdg {
    pub fn new(base: u32, irq: u16) -> Self {
        Wwdg { base, irq, active: false, cfr: 0x7F, ewif: false, t: 0x7F, since: 0, warned: false }
    }
    fn tick(&self, sys: &System) -> u128 {
        (4096u128 << (self.cfr >> 7 & 3)) * PS / super::clocks(sys).pclk1 as u128
    }
    fn count(&self, sys: &System, now: u128) -> u32 {
        let n = (now - self.since) / self.tick(sys);
        // Free running while the watchdog is off.
        (self.t as u128 + 128 - n % 128) as u32 & 0x7F
    }
    fn at(&self, sys: &System, value: u32) -> u128 {
        self.since + u128::from(self.t.saturating_sub(value)) * self.tick(sys)
    }
    fn reset(&mut self, sys: &System) {
        sys.p.soc.reset_request.set(Some("WWDG"));
        self.active = false;
        sys.request_resched();
    }
    fn update_irq(&self, sys: &System) {
        sys.p.soc.irq_level(sys, self.irq, self.base, self.ewif && self.cfr & 1 << 9 != 0);
    }
}

impl Peripheral for Wwdg {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => u32::from(self.active) << 7 | self.count(sys, now_ps(sys)),
            0x04 => self.cfr,
            0x08 => u32::from(self.ewif),
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = now_ps(sys);
        match offset {
            0x00 => {
                let early = self.active && self.count(sys, now) > self.cfr & 0x7F;
                self.active |= v & 0x80 != 0;
                self.t = v & 0x7F;
                self.since = now;
                self.warned = false;
                if self.active && (early || v & 0x40 == 0) {
                    self.reset(sys);
                }
            }
            0x04 => {
                self.t = self.count(sys, now);
                self.since = now;
                // EWI can only be set by software.
                self.cfr = v & 0x3FF | self.cfr & 1 << 9;
            }
            0x08 => self.ewif &= v & 1 != 0,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update_irq(sys);
        sys.request_resched();
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.active.then(|| cycle_of(sys, self.at(sys, if self.warned { 0x3F } else { 0x40 })))
    }
    fn service(&mut self, sys: &System, now: u64) {
        let now = ps_at(sys, now);
        if self.active && !self.warned && now >= self.at(sys, 0x40) {
            self.warned = true;
            self.ewif = true;
            self.update_irq(sys);
        }
        if self.active && now >= self.at(sys, 0x3F) {
            self.reset(sys);
        }
    }
    fn is_enabled(&self) -> bool {
        self.active
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Wwdg::new(self.base, self.irq);
        self.since = now_ps(sys);
        self.update_irq(sys);
    }
}

/// PWR: backup domain access. The deep-sleep selection bits are kept; the
/// core reports a WFI with SLEEPDEEP. Wake-up pins are reported.
pub struct Pwr {
    base: u32,
    cr: u32,
}

impl Pwr {
    pub fn new(base: u32) -> Self {
        Pwr { base, cr: 0 }
    }
}

impl Peripheral for Pwr {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.cr,
            0x04 => 0, // WUF, SBF: only Stop/Standby set them
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let known = if offset == 0 { 0x10F } else { 0 };
        if offset > 4 || v & !known != 0 {
            sys.strict_unmodelled(self.base + offset, true);
        }
        if offset == 0 {
            self.cr = v & 0x103;
            sys.p.st.backup_writable.set(v & 1 << 8 != 0);
        }
    }
    fn reset_model(&mut self, sys: &System) {
        self.cr = 0;
        sys.p.st.backup_writable.set(false);
    }
}

/// CRC-32 (polynomial 0x04C11DB7) with programmable start value and bit
/// reversal; the F030x8 has no programmable polynomial.
pub struct Crc {
    base: u32,
    dr: u32,
    idr: u32,
    cr: u32,
    init: u32,
}

impl Crc {
    pub fn new(base: u32) -> Self {
        Crc { base, dr: 0xFFFF_FFFF, idr: 0, cr: 0, init: 0xFFFF_FFFF }
    }
    fn feed(&mut self, v: u32, bits: u32) {
        let per = |v: u32, w: u32| {
            // Reverse the bits within units of `w` bits.
            (0..32 / w).fold(0, |a, i| {
                let u = v >> (i * w) & (((1u64 << w) - 1) as u32);
                a | (u.reverse_bits() >> (32 - w)) << (i * w)
            })
        };
        let v = match self.cr >> 5 & 3 {
            0 => v,
            1 => per(v, 8),
            2 => per(v, 16.min(bits)),
            _ => per(v, 32.min(bits)),
        };
        self.dr ^= v << (32 - bits);
        for _ in 0..bits {
            self.dr = self.dr << 1 ^ if self.dr >> 31 != 0 { 0x04C1_1DB7 } else { 0 };
        }
    }
}

impl Peripheral for Crc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => if self.cr & 1 << 7 != 0 { self.dr.reverse_bits() } else { self.dr },
            0x04 => self.idr,
            0x08 => self.cr,
            0x10 => self.init,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => self.feed(v, 32),
            0x04 => self.idr = v & 0xFF,
            0x08 => {
                if v & !0xE1 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                self.cr = v & 0xE0;
                if v & 1 != 0 {
                    self.dr = self.init;
                }
            }
            0x10 => self.init = v,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        match offset {
            0x00 => self.feed(v, 8 * size as u32),
            0x04 => self.idr = v & 0xFF,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
    fn reset_model(&mut self, _sys: &System) {
        *self = Crc::new(self.base);
    }
}

/// The RTC of the F030x8: calendar and alarm A. Alarm B, the wake-up timer
/// and the backup registers do not exist; calibration, shift, time stamp
/// and tamper are not modelled.
pub struct Rtc {
    base: u32,
    inner: crate::st::rtc::Rtc,
}

impl Rtc {
    pub fn new(base: u32, irq: u16) -> Self {
        Rtc { base, inner: crate::st::rtc::Rtc::new(base, irq, irq) }
    }
    fn modelled(offset: u32) -> bool {
        matches!(offset, 0x00..=0x10 | 0x1C | 0x24 | 0x28 | 0x40 | 0x44)
    }
}

impl Peripheral for Rtc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        if !Self::modelled(offset) {
            sys.strict_unmodelled(self.base + offset, false);
            return 0;
        }
        let v = self.inner.read(sys, offset);
        // ISR.ALRBWF and WUTWF have no meaning here.
        if offset == 0xC { v & !0x606 } else { v }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let extra = match offset {
            0x08 => 0x7 | 1 << 9 | 1 << 10 | 1 << 13 | 1 << 14 | 1 << 15,
            _ => 0,
        };
        if !Self::modelled(offset) || v & extra != 0 {
            sys.strict_unmodelled(self.base + offset, true);
        }
        if Self::modelled(offset) {
            self.inner.write(sys, offset, v & !extra);
        }
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.inner.next_event(sys)
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.inner.service(sys, now)
    }
    fn system_reset(&mut self, sys: &System) {
        self.inner.system_reset(sys)
    }
    fn reset_model(&mut self, sys: &System) {
        self.inner.reset_model(sys)
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;
    use crate::mcu::Stop;

    const IWDG: u32 = 0x4000_3000;
    const WWDG: u32 = 0x4000_2C00;
    const CRC: u32 = 0x4002_3000;

    #[test]
    fn the_iwdg_resets_after_its_timeout() {
        let mut m = chip();
        w(&m, IWDG + 4, 3);
        assert_eq!(r(&m, IWDG + 4), 0, "protected");
        w(&m, IWDG, 0xCCCC);
        w(&m, IWDG, 0x5555);
        w(&m, IWDG + 4, 0);
        w(&m, IWDG + 8, 99);
        assert_eq!(r(&m, IWDG + 0xC), 3);
        run(&mut m, 1_100);
        assert_eq!(r(&m, IWDG + 0xC), 0);
        w(&m, IWDG, 0xAAAA);
        let t0 = m.now();
        // 100 x 4 / 40 kHz = 10 ms = 80000 cycles.
        assert_eq!(m.run_until(t0 + 100_000, &mut |_, _| Ok(None)), Stop::ResetRequest("IWDG"));
        assert_eq!(m.now() - t0, 80_000);
        assert_clean(&m);
    }

    #[test]
    fn an_early_iwdg_refresh_is_outside_the_window() {
        let mut m = chip();
        w(&m, IWDG, 0xCCCC);
        w(&m, IWDG, 0x5555);
        w(&m, IWDG + 8, 99);
        w(&m, IWDG + 0x10, 50);
        run(&mut m, 60 * 800);
        w(&m, IWDG, 0xAAAA);
        assert_eq!(m.sys.p.soc.reset_request.get(), None);
        run(&mut m, 40 * 800);
        w(&m, IWDG, 0xAAAA);
        assert_eq!(m.sys.p.soc.reset_request.get(), Some("IWDG"));
    }

    #[test]
    fn the_wwdg_warns_then_resets_and_guards_its_window() {
        let mut m = clocked();
        w(&m, WWDG + 4, 0x7F | 1 << 9);
        w(&m, WWDG, 0xFF);
        // 63 ticks of 4096 cycles to 0x40.
        run(&mut m, 63 * 4096 - 1);
        assert!(!pending(&m, 0));
        run(&mut m, 1);
        assert!(pending(&m, 0));
        assert_eq!(r(&m, WWDG), 0xC0);
        let t0 = m.now();
        assert_eq!(m.run_until(t0 + 9000, &mut |_, _| Ok(None)), Stop::ResetRequest("WWDG"));
        assert_eq!(m.now() - t0, 4096);
        let mut m = clocked();
        w(&m, WWDG + 4, 0x50);
        w(&m, WWDG, 0xFF);
        run(&mut m, 4096);
        w(&m, WWDG, 0xFF);
        assert_eq!(m.sys.p.soc.reset_request.get(), Some("WWDG"), "too early");
    }

    #[test]
    fn crc_check_values() {
        let m = clocked();
        // CRC-32/MPEG-2 of "123456789" is 0x0376E6E7, CRC-32 0xCBF43926.
        for b in b"123456789" {
            m.sys.p.write(&m.sys, CRC, 1, *b as u32);
        }
        assert_eq!(r(&m, CRC), 0x0376_E6E7);
        w(&m, CRC + 8, 1 | 1 << 5 | 1 << 7);
        w(&m, CRC, 0x3132_3334);
        w(&m, CRC, 0x3536_3738);
        m.sys.p.write(&m.sys, CRC, 1, 0x39);
        assert_eq!(!r(&m, CRC), 0xCBF4_3926);
        assert_clean(&m);
        w(&m, CRC + 0x14, 1);
        assert_eq!(errors(&m), [CRC + 0x14], "no programmable polynomial");
    }

    const RTC: u32 = 0x4000_2800;

    fn alarm_clock(compare: u32) -> crate::mcu::Mcu {
        let mut m = clocked();
        w(&m, 0x4000_7000, 1 << 8);
        w(&m, 0x4002_1024, 1);
        run(&mut m, 700);
        w(&m, 0x4002_1020, 2 << 8 | 1 << 15);
        w(&m, RTC + 0x24, 0xCA);
        w(&m, RTC + 0x24, 0x53);
        w(&m, RTC + 0xC, 1 << 7);
        run(&mut m, 500);
        // 8 MHz core, 40 kHz LSI. SSR runs 7..0 in steps of 20,000 core cycles.
        w(&m, RTC + 0x10, 99 << 16 | 7);
        w(&m, RTC + 0x1C, 0x8080_8080);
        w(&m, RTC + 0x44, compare);
        w(&m, RTC + 8, 1 << 8 | 1 << 12);
        w(&m, RTC + 0xC, 0);
        w(&m, 0x4001_0400, 1 << 17);
        w(&m, 0x4001_0408, 1 << 17);
        m
    }

    #[test]
    fn rtc_full_compare_interrupts_on_zero_before_the_calendar_rolls() {
        let mut m = alarm_clock(15 << 24);
        run(&mut m, 139_999);
        assert!(!pending(&m, 2));
        run(&mut m, 1);
        assert!(pending(&m, 2));
        assert_eq!(r(&m, RTC + 0x28), 0);
        assert_eq!(r(&m, RTC), 0);
        r(&m, RTC + 4);
        w(&m, RTC + 0xC, 0);
        run(&mut m, 20_000);
        assert_eq!(r(&m, RTC), 1);
        assert_eq!(r(&m, RTC + 0xC) & 1 << 8, 0);
        assert_clean(&m);
    }

    #[test]
    fn rtc_clock_stop_without_intervening_reads_restarts_the_alarm_period() {
        let mut m = alarm_clock(15 << 24);
        run(&mut m, 30_000);
        w(&m, 0x4002_1020, 2 << 8);
        run(&mut m, 160_000);
        w(&m, 0x4002_1020, 2 << 8 | 1 << 15);
        assert_eq!(r(&m, RTC + 0xC) & 1 << 8, 0);
        run(&mut m, 139_999);
        assert!(!pending(&m, 2));
        run(&mut m, 1);
        assert!(pending(&m, 2));
        assert_clean(&m);
    }

    #[test]
    fn rtc_partial_compare_repeats_and_rechecks_after_flag_clear() {
        let mut m = alarm_clock(2 << 24 | 1);
        for (i, ssr) in [5, 1, 5, 1].into_iter().enumerate() {
            run(&mut m, if i == 0 { 39_999 } else { 79_999 });
            assert_eq!(r(&m, RTC + 0xC) & 1 << 8, 0);
            run(&mut m, 1);
            assert_ne!(r(&m, RTC + 0xC) & 1 << 8, 0);
            assert_eq!(r(&m, RTC + 0x28), ssr);
            r(&m, RTC + 4);
            w(&m, RTC + 0xC, 0);
        }
        assert_clean(&m);
    }

    #[test]
    fn rtc_alarm_compare_obeys_protection_and_rejects_reserved_bits() {
        let mut m = alarm_clock(15 << 24 | 8);
        w(&m, RTC + 0x44, 0);
        run(&mut m, 320_000);
        assert!(!pending(&m, 2));
        assert_eq!(r(&m, RTC + 0x44), 15 << 24 | 8);
        w(&m, RTC + 8, 0);
        w(&m, RTC + 0x24, 0xFF);
        w(&m, RTC + 0x44, 0);
        assert_eq!(r(&m, RTC + 0x44), 15 << 24 | 8);
        assert_clean(&m);
        w(&m, RTC + 0x24, 0xCA);
        w(&m, RTC + 0x24, 0x53);
        w(&m, RTC + 0x44, 1 << 15);
        w(&m, RTC + 0x48, 0);
        assert_eq!(errors(&m), [RTC + 0x44, RTC + 0x48]);
    }

    #[test]
    fn the_rtc_alarm_reaches_the_shared_vector() {
        let mut m = clocked();
        w(&m, 0x4000_7000, 1 << 8);
        w(&m, 0x4002_1024, 1);
        run(&mut m, 700);
        w(&m, 0x4002_1020, 2 << 8 | 1 << 15);
        let rtc = 0x4000_2800;
        w(&m, rtc + 0x24, 0xCA);
        w(&m, rtc + 0x24, 0x53);
        w(&m, rtc + 0xC, 1 << 7);
        run(&mut m, 500);
        assert_ne!(r(&m, rtc + 0xC) & 1 << 6, 0);
        w(&m, rtc + 0x10, 99 << 16 | 399); // 40 kHz / 100 / 400 = 1 Hz
        w(&m, rtc, 0x0023_5958);
        w(&m, rtc + 4, 0x0024_5231);
        w(&m, rtc + 0x1C, 1 << 31); // 00:00:00 any day
        w(&m, rtc + 8, 1 << 8 | 1 << 12);
        w(&m, rtc + 0xC, 0);
        w(&m, 0x4001_0400, 1 << 17);
        w(&m, 0x4001_0408, 1 << 17);
        run(&mut m, 15_900_000);
        assert!(!pending(&m, 2));
        run(&mut m, 200_000);
        assert!(pending(&m, 2));
        assert_eq!((r(&m, rtc), r(&m, rtc + 4)), (0, 0x0025_6101));
        assert_clean(&m);
        r(&m, rtc + 0x50);
        w(&m, rtc + 0x14, 1);
        assert_eq!(errors(&m), [rtc + 0x50, rtc + 0x14]);
    }
}
