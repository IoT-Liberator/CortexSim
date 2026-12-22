//! Real-time clock (UM ch. 15): a 20-bit prescaler and a 32-bit counter in
//! the backup domain, written in configuration mode, with second, alarm and
//! overflow flags. Time runs from RTCCLK as RCU_BDCTL selects it.
//!
//! PSC, CNT and ALRM survive a system reset; INTEN and the flags do not.
//! Writes need PMU_CTL.BKPWEN.

use super::{cycle_at, now_ps, PS};
use crate::peripherals::Peripheral;
use crate::system::System;

const SCIF: u32 = 1;
const ALRMIF: u32 = 1 << 1;
const OVIF: u32 = 1 << 2;
const RSYNF: u32 = 1 << 3;
const CMF: u32 = 1 << 4;
const LWOFF: u32 = 1 << 5;
const FLAGS: u32 = SCIF | ALRMIF | OVIF;

pub struct Rtc {
    base: u32,
    irq: u16,
    inten: u32,
    flags: u32,
    psc: u32,
    cnt: u32,
    alrm: u32,
    div: u32,
    /// Registers written in configuration mode, not yet taken over.
    shadow: Option<(u32, u32, u32)>,
    /// PSC or CNT was written (reloads the divider).
    reload: bool,
    /// RTCCLK in use, the time it was taken up, and the ticks counted since.
    hz: u32,
    origin: u128,
    ticks: u64,
    /// Ticks since `origin` at which RSYNF and LWOFF come up.
    sync_at: Option<u64>,
    write_done_at: Option<u64>,
    epoch: u32,
}

impl Rtc {
    pub fn new(base: u32, irq: u16) -> Self {
        Rtc {
            base,
            irq,
            inten: 0,
            flags: 0,
            psc: 0x8000,
            cnt: 0,
            alrm: 0xFFFF_FFFF,
            div: 0x8000,
            shadow: None,
            reload: false,
            hz: 0,
            origin: 0,
            ticks: 0,
            sync_at: Some(1),
            write_done_at: None,
            epoch: 0,
        }
    }

    fn update(&self, sys: &System) {
        sys.p.f4.irq_level(sys, self.irq, self.base, self.flags & self.inten & FLAGS != 0);
    }

    /// Count `n` RTCCLK periods.
    fn count(&mut self, sys: &System, n: u64) {
        if n <= self.div as u64 {
            self.div -= n as u32;
            return;
        }
        let n = n - self.div as u64 - 1;
        let period = self.psc as u64 + 1;
        let seconds = 1 + n / period;
        self.div = self.psc - (n % period) as u32;
        self.flags |= SCIF;
        let end = self.cnt as u64 + seconds;
        if end > u32::MAX as u64 {
            self.flags |= OVIF;
        }
        if (self.alrm.wrapping_sub(self.cnt).wrapping_sub(1) as u64) < seconds {
            self.flags |= ALRMIF;
            sys.p.f4.exti_internal_edge(sys, 17);
        }
        self.cnt = end as u32;
    }

    fn sync(&mut self, sys: &System) {
        let hub = &sys.p.f4;
        if hub.backup_resets.get() != self.epoch {
            let (inten, flags) = (self.inten, self.flags);
            *self = Rtc::new(self.base, self.irq);
            (self.inten, self.flags, self.epoch) = (inten, flags, hub.backup_resets.get());
            self.origin = now_ps(sys);
        }
        let now = now_ps(sys);
        if self.hz != 0 {
            let total = ((now - self.origin) * self.hz as u128 / PS) as u64;
            let n = total - self.ticks;
            if n != 0 {
                self.count(sys, n);
                self.ticks = total;
            }
            if self.sync_at.is_some_and(|t| total >= t) {
                self.sync_at = None;
                self.flags |= RSYNF;
            }
            if self.write_done_at.is_some_and(|t| total >= t) {
                self.write_done_at = None;
            }
        }
        if hub.rtc_hz.get() != self.hz {
            // Waits not finished yet run on with the new clock.
            for w in [&mut self.sync_at, &mut self.write_done_at] {
                *w = w.map(|t| t.saturating_sub(self.ticks).max(1));
            }
            self.hz = hub.rtc_hz.get();
            self.origin = now;
            self.ticks = 0;
        }
        self.update(sys);
    }

    fn high(v: &mut u32, x: u32) {
        *v = *v & 0xFFFF | x << 16;
    }
    fn low(v: &mut u32, x: u32) {
        *v = *v & 0xFFFF_0000 | x;
    }
}

impl Peripheral for Rtc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys);
        match offset {
            0x00 => self.inten,
            0x04 => {
                self.flags
                    | if self.shadow.is_some() { CMF } else { 0 }
                    | if self.write_done_at.is_none() { LWOFF } else { 0 }
            }
            0x10 => self.div >> 16,
            0x14 => self.div & 0xFFFF,
            0x18 => self.cnt >> 16,
            0x1C => self.cnt & 0xFFFF,
            _ => {
                // PSC and ALRM are write-only.
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.sync(sys);
        if !sys.p.f4.backup_writable.get() {
            return;
        }
        let x = v & 0xFFFF;
        match (offset, &mut self.shadow) {
            (0x00, _) => self.inten = v & 7,
            (0x04, _) => {
                // The flags and RSYNF are cleared by writing 0.
                self.flags &= v | !(FLAGS | RSYNF);
                if self.flags & RSYNF == 0 && self.sync_at.is_none() {
                    self.sync_at = Some(self.ticks + 1);
                }
                match (v & CMF != 0, self.shadow) {
                    (true, None) => {
                        if self.write_done_at.is_some() {
                            // Entered before the last write finished.
                            sys.strict_unmodelled(self.base + offset, true);
                        }
                        self.shadow = Some((self.psc, self.cnt, self.alrm));
                    }
                    (false, Some((p, c, a))) => {
                        self.shadow = None;
                        (self.psc, self.cnt, self.alrm) = (p & 0xF_FFFF, c, a);
                        if std::mem::take(&mut self.reload) {
                            self.div = self.psc;
                        }
                        // The write takes at least three RTCCLK periods.
                        self.write_done_at = Some(self.ticks + 3);
                    }
                    _ => {}
                }
            }
            (0x08, Some(s)) => (Self::high(&mut s.0, v & 0xF), self.reload = true).1,
            (0x0C, Some(s)) => (Self::low(&mut s.0, x), self.reload = true).1,
            (0x18, Some(s)) => (Self::high(&mut s.1, x), self.reload = true).1,
            (0x1C, Some(s)) => (Self::low(&mut s.1, x), self.reload = true).1,
            (0x20, Some(s)) => Self::high(&mut s.2, x),
            (0x24, Some(s)) => Self::low(&mut s.2, x),
            // Outside configuration mode the writes have no effect.
            (0x08 | 0x0C | 0x18 | 0x1C | 0x20 | 0x24, None) => {}
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update(sys);
        sys.request_resched();
    }

    /// The next second, when something waits for it.
    fn next_event(&self, sys: &System) -> Option<u64> {
        let hub = &sys.p.f4;
        if hub.rtc_hz.get() != self.hz || hub.backup_resets.get() != self.epoch {
            return Some(crate::f4::F4Hub::now(sys));
        }
        let line = hub.exti.borrow().rtsr >> 17 & 1 != 0;
        if self.hz == 0 || (self.inten == 0 && !line) {
            return None;
        }
        let t = (self.ticks + self.div as u64 + 1) as u128 * PS;
        Some(cycle_at(sys, self.origin + t.div_ceil(self.hz as u128)))
    }

    fn service(&mut self, sys: &System, _now: u64) {
        self.sync(sys);
    }

    /// The RTC core is in the backup domain; the APB side is reset.
    fn reset_model(&mut self, sys: &System) {
        self.sync(sys);
        self.inten = 0;
        self.flags = 0;
        self.shadow = None;
        self.reload = false;
        self.sync_at = Some(self.ticks + 1);
        self.write_done_at = None;
        self.update(sys);
    }
}
