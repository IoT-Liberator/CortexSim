//! STM32F4 real-time clock (RM0402 §22) in the backup domain: calendar
//! (TR/DR/SSR with their shadow registers), prescalers, initialisation
//! mode, write protection, wake-up timer, alarms A and B, and the twenty
//! backup registers.
//!
//! Time runs from RTCCLK as RCC selects it (`F4Hub::rtc_hz`). The
//! calendar is a count of ck_spre seconds since the last exit from
//! initialisation, plus the time and date written then. INITF and RSF
//! come up after two RTCCLK periods. Registers survive a system reset
//! (backup domain); writes need PWR_CR.DBP and, for the protected ones,
//! the WPR key sequence.
//!
//! Not modelled (reported when used): smooth and coarse calibration,
//! shift, time stamp, tamper, the reference clock input, the calibration
//! output, daylight-saving bits; alarm sub-second matching is ignored.

use super::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;

const ISR_ALRAWF: u32 = 1;
const ISR_ALRBWF: u32 = 1 << 1;
const ISR_WUTWF: u32 = 1 << 2;
const ISR_INITS: u32 = 1 << 4;
const ISR_RSF: u32 = 1 << 5;
const ISR_INITF: u32 = 1 << 6;
const ISR_INIT: u32 = 1 << 7;
const ISR_ALRAF: u32 = 1 << 8;
const ISR_ALRBF: u32 = 1 << 9;
const ISR_WUTF: u32 = 1 << 10;

const CR_WUCKSEL: u32 = 7;
const CR_ALRAE: u32 = 1 << 8;
const CR_ALRBE: u32 = 1 << 9;
const CR_WUTE: u32 = 1 << 10;
const CR_ALRAIE: u32 = 1 << 12;
const CR_ALRBIE: u32 = 1 << 13;
const CR_WUTIE: u32 = 1 << 14;

const PS: u128 = 1_000_000_000_000;

fn bcd(v: u32) -> u32 {
    (v / 10) << 4 | (v % 10)
}
fn unbcd(v: u32) -> u32 {
    (v >> 4) * 10 + (v & 0xF)
}

/// Days from 2000-01-01 to `y-m-d` (y 0..99 for 2000..2099).
fn days_from_civil(y: u32, m: u32, d: u32) -> u64 {
    let y = 2000 + y as i64 - i64::from(m <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let m = m as i64;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    (era * 146_097 + doe - 730_425) as u64
}

fn civil_from_days(z: u64) -> (u32, u32, u32) {
    let z = z as i64 + 730_425;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = (y + i64::from(m <= 2) - 2000) as u32;
    (y, m, d)
}

pub struct Rtc {
    base: u32,
    irq_wkup: u16,
    irq_alarm: u16,
    tr: u32,
    dr: u32,
    cr: u32,
    isr: u32,
    prer: u32,
    wutr: u32,
    alrmar: u32,
    alrmbr: u32,
    bkp: [u32; 20],
    tafcr: u32,
    /// WPR: 0 locked, 1 first key seen, 2 unlocked.
    key: u8,
    /// Seconds since 2000-01-01 00:00:00 at `epoch_ps`, when running.
    epoch_s: u64,
    epoch_ps: u128,
    running: bool,
    init_at_ps: Option<u128>,
    /// Next wake-up timer expiry and next alarm checks.
    wut_next_ps: Option<u128>,
    last_second: u64,
    /// `F4Hub::backup_resets` this state belongs to.
    backup_epoch: u32,
}

impl Rtc {
    pub fn new(base: u32, irq_wkup: u16, irq_alarm: u16) -> Self {
        Rtc {
            base,
            irq_wkup,
            irq_alarm,
            tr: 0,
            dr: 0x2101,
            cr: 0,
            isr: 0x07,
            prer: 0x007F_00FF,
            wutr: 0xFFFF,
            alrmar: 0,
            alrmbr: 0,
            bkp: [0; 20],
            tafcr: 0,
            key: 0,
            epoch_s: 0,
            epoch_ps: 0,
            running: true,
            init_at_ps: None,
            wut_next_ps: None,
            last_second: 0,
            backup_epoch: 0,
        }
    }

    fn now_ps(sys: &System) -> u128 {
        sys.p.f4.clocks.borrow().ps(F4Hub::now(sys))
    }

    fn hz(sys: &System) -> u32 {
        sys.p.f4.rtc_hz.get()
    }

    /// One ck_spre period in ps (0: no clock).
    fn second_ps(&self, sys: &System) -> u128 {
        let hz = Self::hz(sys) as u128;
        if hz == 0 {
            return 0;
        }
        let a = ((self.prer >> 16) & 0x7F) as u128 + 1;
        let s = (self.prer & 0x7FFF) as u128 + 1;
        PS * a * s / hz
    }

    fn rtcclk_ps(sys: &System) -> u128 {
        let hz = Self::hz(sys) as u128;
        if hz == 0 { 0 } else { PS / hz }
    }

    /// Seconds since 2000 now.
    fn seconds(&self, sys: &System, now: u128) -> u64 {
        let sp = self.second_ps(sys);
        if !self.running || sp == 0 || now < self.epoch_ps {
            return self.epoch_s;
        }
        self.epoch_s + ((now - self.epoch_ps) / sp) as u64
    }

    fn calendar_from(&self, s: u64) -> (u32, u32) {
        let days = s / 86_400;
        let t = (s % 86_400) as u32;
        let (y, m, d) = civil_from_days(days);
        // 2000-01-01 was a Saturday (6).
        let wd = ((days + 5) % 7 + 1) as u32;
        let tr = bcd(t / 3600) << 16 | bcd(t / 60 % 60) << 8 | bcd(t % 60);
        let dr = bcd(y) << 16 | wd << 13 | bcd(m) << 8 | bcd(d);
        (tr, dr)
    }

    fn seconds_from(tr: u32, dr: u32) -> u64 {
        let h = unbcd((tr >> 16) & 0x3F);
        let mi = unbcd((tr >> 8) & 0x7F);
        let se = unbcd(tr & 0x7F);
        let y = unbcd((dr >> 16) & 0xFF);
        let m = unbcd((dr >> 8) & 0x1F).max(1);
        let d = unbcd(dr & 0x3F).max(1);
        days_from_civil(y, m, d) * 86_400 + (h * 3600 + mi * 60 + se) as u64
    }

    /// Bring flags and calendar to `now`.
    fn advance(&mut self, sys: &System, now: u128) {
        let epoch = sys.p.f4.backup_resets.get();
        if epoch != self.backup_epoch {
            // A backup domain reset since the last access.
            *self = Rtc::new(self.base, self.irq_wkup, self.irq_alarm);
            self.backup_epoch = epoch;
            self.epoch_ps = now;
        }
        if let Some(t) = self.init_at_ps {
            if now >= t {
                self.isr |= ISR_INITF;
                self.init_at_ps = None;
            }
        }
        let rsf_ok = self.isr & ISR_INIT == 0 && Self::hz(sys) != 0;
        if rsf_ok && self.isr & ISR_RSF == 0 {
            // Shadow registers copied every two RTCCLK periods.
            self.isr |= ISR_RSF;
        }
        if self.running && self.isr & ISR_INIT == 0 && self.second_ps(sys) != 0 {
            let s = self.seconds(sys, now);
            let (tr, dr) = self.calendar_from(s);
            self.tr = tr;
            self.dr = dr;
            if s != self.last_second {
                for sec in (self.last_second + 1)..=s.min(self.last_second + 86_400) {
                    self.check_alarms(sys, sec);
                }
                self.last_second = s;
            }
        }
        while let Some(t) = self.wut_next_ps {
            if now < t {
                break;
            }
            self.isr |= ISR_WUTF;
            sys.p.f4.exti_internal_edge(sys, 22);
            let p = self.wut_period_ps(sys);
            self.wut_next_ps = if p == 0 { None } else { Some(t + p) };
        }
        self.update_irq(sys);
    }

    fn alarm_matches(alrm: u32, tr: u32, dr: u32) -> bool {
        let field = |mask_bit: u32, a: u32, b: u32| alrm & (1 << mask_bit) != 0 || a == b;
        let sec = field(7, alrm & 0x7F, tr & 0x7F);
        let min = field(15, (alrm >> 8) & 0x7F, (tr >> 8) & 0x7F);
        let hr = field(23, (alrm >> 16) & 0x7F, (tr >> 16) & 0x7F);
        let day = if alrm & (1 << 31) != 0 {
            true
        } else if alrm & (1 << 30) != 0 {
            (alrm >> 24) & 0xF == (dr >> 13) & 7
        } else {
            (alrm >> 24) & 0x3F == dr & 0x3F
        };
        sec && min && hr && day
    }

    fn check_alarms(&mut self, sys: &System, sec: u64) {
        let (tr, dr) = self.calendar_from(sec);
        let mut hit = false;
        if self.cr & CR_ALRAE != 0 && Self::alarm_matches(self.alrmar, tr, dr) {
            self.isr |= ISR_ALRAF;
            hit = true;
        }
        if self.cr & CR_ALRBE != 0 && Self::alarm_matches(self.alrmbr, tr, dr) {
            self.isr |= ISR_ALRBF;
            hit = true;
        }
        if hit {
            sys.p.f4.exti_internal_edge(sys, 17);
        }
    }

    fn wut_period_ps(&self, sys: &System) -> u128 {
        let ticks = self.wutr as u128 + 1;
        match self.cr & CR_WUCKSEL {
            0..=3 => {
                let div = 16u128 >> (3 - (self.cr & 3));
                Self::rtcclk_ps(sys) * div * ticks
            }
            4 | 5 => self.second_ps(sys) * ticks,
            _ => self.second_ps(sys) * (ticks + 0x10000),
        }
    }

    fn update_irq(&self, sys: &System) {
        // The NVIC lines are driven through EXTI 17 and 22 (edges); the
        // flags stay until software clears them.
        let _ = (self.irq_wkup, self.irq_alarm, sys);
    }

    fn writable(&self, sys: &System) -> bool {
        sys.p.f4.backup_writable.get()
    }

    fn unlocked(&self) -> bool {
        self.key == 2
    }

    /// The calendar is held at TR/DR from now (entering initialisation).
    fn freeze(&mut self, sys: &System, now: u128) {
        self.epoch_s = self.seconds(sys, now);
        self.epoch_ps = now;
        self.running = false;
    }

    fn start(&mut self, now: u128) {
        self.epoch_s = Self::seconds_from(self.tr, self.dr);
        self.epoch_ps = now;
        self.last_second = self.epoch_s;
        self.running = true;
    }
}

impl Peripheral for Rtc {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = Self::now_ps(sys);
        self.advance(sys, now);
        match offset {
            0x00 => self.tr,
            0x04 => self.dr,
            0x08 => self.cr,
            0x0C => self.isr | if self.dr & 0x00FF_0000 != 0 { ISR_INITS } else { 0 },
            0x10 => self.prer,
            0x14 => self.wutr,
            0x18 => 0,
            0x1C => self.alrmar,
            0x20 => self.alrmbr,
            0x24 => 0,
            0x28 => {
                // SSR counts down from PREDIV_S within the second.
                let sp = self.second_ps(sys);
                let s = (self.prer & 0x7FFF) as u128;
                if sp == 0 || !self.running { s as u32 } else {
                    let into = (now - self.epoch_ps) % sp;
                    (s - into * (s + 1) / sp).min(s) as u32
                }
            }
            0x40 => self.tafcr,
            0x44 | 0x48 => 0,
            0x50..=0x9C => self.bkp[((offset - 0x50) / 4) as usize],
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = Self::now_ps(sys);
        self.advance(sys, now);
        if !self.writable(sys) {
            // Backup domain write-protected (PWR_CR.DBP = 0): ignored.
            return;
        }
        if offset == 0x24 {
            self.key = match (self.key, v & 0xFF) {
                (0, 0xCA) => 1,
                (1, 0x53) => 2,
                _ => 0,
            };
            return;
        }
        if (0x50..=0x9C).contains(&offset) {
            self.bkp[((offset - 0x50) / 4) as usize] = v;
            return;
        }
        let protected = !matches!(offset, 0x0C) || v & ISR_INIT != self.isr & ISR_INIT;
        if offset == 0x0C {
            // Flags are rc_w0; INIT needs the key.
            let clear = !v & (ISR_ALRAF | ISR_ALRBF | ISR_WUTF | ISR_RSF | (1 << 11) | (1 << 12) | (1 << 13) | (1 << 14));
            self.isr &= !clear;
            if self.unlocked() {
                if v & ISR_INIT != 0 && self.isr & ISR_INIT == 0 {
                    self.isr |= ISR_INIT;
                    self.freeze(sys, now);
                    self.init_at_ps = Some(now + 2 * Self::rtcclk_ps(sys));
                } else if v & ISR_INIT == 0 && self.isr & ISR_INIT != 0 {
                    self.isr &= !(ISR_INIT | ISR_INITF);
                    self.init_at_ps = None;
                    self.isr &= !ISR_RSF;
                    self.start(now);
                }
            }
            self.update_irq(sys);
            return;
        }
        if protected && !self.unlocked() {
            return;
        }
        let init = self.isr & ISR_INITF != 0;
        match offset {
            0x00 if init => self.tr = v & 0x007F_7F7F,
            0x04 if init => self.dr = v & 0x00FF_FF3F,
            0x10 if init => self.prer = v & 0x007F_7FFF,
            0x00 | 0x04 | 0x10 => {}
            0x08 => {
                let was = self.cr;
                self.cr = v & 0x00FF_FF7F;
                if v & ((1 << 23) | (1 << 11) | (1 << 4) | (1 << 5) | (3 << 16) | (1 << 7)) != 0 {
                    // Calibration output, time stamp, bypass shadow,
                    // reference clock, daylight saving.
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if self.cr & CR_WUTE != 0 && was & CR_WUTE == 0 {
                    let p = self.wut_period_ps(sys);
                    self.wut_next_ps = if p == 0 { None } else { Some(now + p) };
                }
                if self.cr & CR_WUTE == 0 {
                    self.wut_next_ps = None;
                    self.isr |= ISR_WUTWF;
                } else {
                    self.isr &= !ISR_WUTWF;
                }
                self.isr = if self.cr & CR_ALRAE == 0 { self.isr | ISR_ALRAWF } else { self.isr & !ISR_ALRAWF };
                self.isr = if self.cr & CR_ALRBE == 0 { self.isr | ISR_ALRBWF } else { self.isr & !ISR_ALRBWF };
                let _ = (CR_ALRAIE, CR_ALRBIE, CR_WUTIE);
                sys.request_resched();
            }
            0x14 if self.cr & CR_WUTE == 0 => self.wutr = v & 0xFFFF,
            0x1C if self.cr & CR_ALRAE == 0 => self.alrmar = v,
            0x20 if self.cr & CR_ALRBE == 0 => self.alrmbr = v,
            0x14 | 0x1C | 0x20 => {}
            0x40 => {
                self.tafcr = v;
                if v & 0x0004_0007 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x44 | 0x48 => {}
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        let c = sys.p.f4.clocks.borrow();
        let mut t: Option<u128> = self.wut_next_ps;
        if let Some(i) = self.init_at_ps {
            t = Some(t.map_or(i, |x| x.min(i)));
        }
        if self.cr & (CR_ALRAE | CR_ALRBE) != 0 && self.running {
            let sp = self.second_ps(sys);
            if sp != 0 {
                let next = self.epoch_ps + (self.last_second - self.epoch_s + 1) as u128 * sp;
                t = Some(t.map_or(next, |x| x.min(next)));
            }
        }
        t.map(|ps| c.cycle_at_ps(ps))
    }

    fn service(&mut self, sys: &System, now: u64) {
        let ps = sys.p.f4.clocks.borrow().ps(now);
        self.advance(sys, ps);
    }

    /// The RTC is in the backup domain: a system reset leaves it.
    fn system_reset(&mut self, _sys: &System) {
        self.key = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_dates_round_trip() {
        for days in [0u64, 59, 60, 365, 366, 10_000, 36_524] {
            let (y, m, d) = civil_from_days(days);
            assert_eq!(days_from_civil(y, m, d), days, "{y}-{m}-{d}");
        }
        assert_eq!(civil_from_days(0), (0, 1, 1));
        assert_eq!(civil_from_days(59), (0, 2, 29));
    }

    #[test]
    fn calendar_fields_are_bcd() {
        let r = Rtc::new(0, 3, 41);
        let s = Rtc::seconds_from(0x0012_3456, 0x0024_D231);
        let (tr, dr) = r.calendar_from(s);
        assert_eq!(tr, 0x0012_3456);
        // 2024-12-31 was a Tuesday (2).
        assert_eq!(dr, 0x0024_5231);
    }
}
