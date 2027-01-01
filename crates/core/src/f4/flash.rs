//! STM32F4 embedded-flash interface (RM0402 §3.4-§3.8): ACR, key unlock, CR/SR,
//! programming, sector and mass erase with deterministic busy times, the
//! error flags, and the option bytes in OPTCR (write protection, watchdog
//! and reset options). A program access with a wrong size, across a 128-bit
//! row, into a protected sector or with PG clear changes nothing.
//!
//! Simplified: the array changes when an operation starts, and the core
//! does not stall on flash accesses while one runs. Changing the read
//! protection level or SPRMOD is reported.

use crate::peripherals::Peripheral;
use crate::system::System;

const BASE: u32 = 0x4002_3C00;
const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;
const OPTKEY1: u32 = 0x0819_2A3B;
const OPTKEY2: u32 = 0x4C5D_6E7F;

/// Busy time per programmed access (STM32F412 datasheet: 16 us typical).
const PROGRAM_US: u64 = 16;
/// Typical sector erase times by size and parallelism (STM32F412
/// datasheet, flash characteristics): 16 KiB 400/300/250 ms, 64 KiB
/// 1200/700/550 ms, 128 KiB 2000/1300/1000 ms for x8/x16/x32 (x64, which
/// needs VPP, is taken as x32). `psize` is CR.PSIZE.
pub fn erase_us(sector: u32, psize: u32) -> u64 {
    let ms = |x8: u64, x16: u64, x32: u64| match psize {
        0 => x8,
        1 => x16,
        _ => x32,
    } * 1000;
    match sector {
        0..=3 => ms(400, 300, 250),
        4 => ms(1200, 700, 550),
        _ => ms(2000, 1300, 1000),
    }
}

/// Sector layout of the 512 KiB parts: 4x16, 1x64, 3x128 KiB.
pub fn sector_range(sector: u32) -> Option<(u32, u32)> {
    let base = 0x0800_0000;
    Some(match sector {
        0..=3 => (base + sector * 0x4000, 0x4000),
        4 => (base + 0x1_0000, 0x1_0000),
        5..=7 => (base + 0x2_0000 + (sector - 5) * 0x2_0000, 0x2_0000),
        _ => return None,
    })
}

/// Mass erase time by parallelism (DS11139 flash characteristics, typical).
pub fn mass_erase_us(psize: u32) -> u64 {
    [16_000_000, 11_000_000, 8_000_000, 8_000_000][psize as usize & 3]
}

const EOP: u32 = 1;
const OPERR: u32 = 1 << 1;
const WRPERR: u32 = 1 << 4;
const PGAERR: u32 = 1 << 5;
const PGPERR: u32 = 1 << 6;
const PGSERR: u32 = 1 << 7;
const EOPIE: u32 = 1 << 24;
const ERRIE: u32 = 1 << 25;
const STRT: u32 = 1 << 16;
const IRQ: u16 = 4;

fn sector_of(addr: u32) -> u32 {
    match addr - 0x0800_0000 {
        a @ 0..=0xFFFF => a >> 14,
        0x1_0000..=0x1_FFFF => 4,
        a => 4 + (a >> 17),
    }
}

pub struct Flash {
    acr: u32,
    key_state: u8,
    optkey_state: u8,
    locked: bool,
    optlocked: bool,
    cr: u32,
    sr: u32,
    /// OPTCR as written, and as last programmed.
    optcr: u32,
    opt_programmed: u32,
    busy_until: u64,
}

impl Flash {
    pub fn new() -> Self {
        Flash {
            acr: 0,
            key_state: 0,
            optkey_state: 0,
            locked: true,
            optlocked: true,
            // LOCK (bit 31) is kept in `locked`; CR reads OR it in.
            cr: 0,
            sr: 0,
            optcr: 0x7FFF_AAEC,
            opt_programmed: 0x7FFF_AAEC,
            busy_until: 0,
        }
    }

    fn busy(&self, now: u64) -> bool {
        now < self.busy_until
    }

    fn finish(&mut self, now: u64, sys: &System) {
        if self.busy_until != 0 && now >= self.busy_until {
            self.busy_until = 0;
            self.cr &= !STRT;
            self.optcr &= !2;
            // FLASH_SR: EOP is set only with EOPIE.
            if self.cr & EOPIE != 0 {
                self.sr |= EOP;
            }
            self.update_irq(sys);
        }
    }

    fn update_irq(&self, sys: &System) {
        let l = (self.cr & EOPIE != 0 && self.sr & EOP != 0) || (self.cr & ERRIE != 0 && self.sr & OPERR != 0);
        sys.p.soc.irq_level(sys, IRQ, BASE, l);
    }

    /// An operation refused: its flag, and OPERR when errors interrupt.
    fn error(&mut self, sys: &System, flag: u32) {
        self.sr |= flag | if self.cr & ERRIE != 0 { OPERR } else { 0 };
        self.update_irq(sys);
    }

    /// nWRP bit clear: the sector is write-protected.
    fn protected(&self, sector: u32) -> bool {
        self.opt_programmed & (1 << (16 + sector)) == 0
    }

    fn start(&mut self, sys: &System, us: u64) -> (u64, u64) {
        let now = crate::soc::Soc::now(sys);
        let from = now.max(self.busy_until);
        let cyc = us * sys.p.soc.clocks.borrow().current().core_hz as u64 / 1_000_000;
        self.busy_until = from + cyc.max(1);
        sys.request_resched();
        (now, self.busy_until)
    }

    fn start_erase(&mut self, sys: &System) {
        let psize = (self.cr >> 8) & 3;
        let (addr, len, us) = if self.cr & (1 << 2) != 0 {
            // Mass erase (also with SER set).
            if (0..8).any(|s| self.protected(s)) {
                return self.error(sys, WRPERR);
            }
            (0x0800_0000, 0x8_0000, mass_erase_us(psize))
        } else if self.cr & (1 << 1) != 0 {
            let snb = (self.cr >> 3) & 0xF;
            match sector_range(snb) {
                Some((a, l)) if !self.protected(snb) => (a, l, erase_us(snb, psize)),
                _ => return self.error(sys, WRPERR),
            }
        } else {
            // STRT without SER or MER: unpredictable.
            sys.strict_unmodelled(BASE + 0x10, true);
            return;
        };
        let (from, to) = self.start(sys, us);
        sys.p.st.flash_erase_req.borrow_mut().push((addr, len, from, to));
    }

    fn publish_options(&self, sys: &System) {
        let sig = &sys.p.st.sig;
        let o = self.opt_programmed;
        sig.hw_watchdog.set(o & (1 << 5) == 0);
        sig.rst_on_stop.set(o & (1 << 6) == 0);
        sig.rst_on_standby.set(o & (1 << 7) == 0);
    }
}

impl Default for Flash {
    fn default() -> Self {
        Self::new()
    }
}

impl Peripheral for Flash {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.acr),
            0x10 => Some(self.cr),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = crate::soc::Soc::now(sys);
        self.finish(now, sys);
        match offset {
            0x00 => self.acr,
            0x04 | 0x08 => 0,
            0x0C => self.sr | if self.busy(now) { 1 << 16 } else { 0 },
            0x10 => self.cr | if self.locked { 1 << 31 } else { 0 },
            0x14 => self.optcr | u32::from(self.optlocked),
            _ => {
                sys.strict_unmodelled(BASE + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        self.finish(now, sys);
        match offset {
            0x00 => {
                self.acr = v & 0x1F0F;
                // ICRST/DCRST are write-only strobes.
                self.acr &= !0x1800;
            }
            0x04 => {
                // A wrong key locks the interface until reset (and raises a
                // bus fault on silicon).
                if self.locked {
                    match (self.key_state, v) {
                        (0, KEY1) => self.key_state = 1,
                        (1, KEY2) => {
                            self.key_state = 0;
                            self.locked = false;
                        }
                        _ => {
                            self.key_state = 2;
                            sys.strict_unmodelled(BASE + offset, true);
                        }
                    }
                }
            }
            0x08 => {
                match (self.optkey_state, v) {
                    (0, OPTKEY1) => self.optkey_state = 1,
                    (1, OPTKEY2) => {
                        self.optkey_state = 0;
                        self.optlocked = false;
                    }
                    _ => self.optkey_state = 2,
                }
            }
            0x0C => {
                // Write 1 to clear EOP/OPERR/WRPERR/PGAERR/PGPERR/PGSERR/RDERR.
                self.sr &= !(v & 0x1F3);
                self.update_irq(sys);
            }
            0x10 => {
                if v & (1 << 31) != 0 {
                    self.locked = true;
                }
                if self.locked {
                    // Writes to CR are ignored while locked.
                    self.cr &= !1;
                    sys.p.f4.flash_pg.set(false);
                    return;
                }
                self.cr = (v & 0x0301_037F) | (self.cr & if self.busy(now) { STRT } else { 0 });
                self.update_irq(sys);
                sys.p.f4.flash_pg.set(self.cr & 1 != 0);
                if v & STRT != 0 {
                    if self.busy(now) {
                        sys.strict_unmodelled(BASE + offset, true);
                    } else {
                        self.start_erase(sys);
                        if self.busy_until == 0 {
                            self.cr &= !STRT;
                        }
                    }
                }
            }
            0x14 => {
                if self.optlocked {
                    return;
                }
                self.optcr = (v & 0x8FFF_FFEC) | (self.optcr & 0x7000_0012);
                if v & 2 != 0 && !self.busy(now) {
                    // OPTSTRT erases and programs the option sector. The
                    // time is not in the datasheet: taken as a 16 KiB
                    // sector erase.
                    if (self.optcr ^ self.opt_programmed) & 0x8000_FF00 != 0 {
                        // Read protection level or SPRMOD.
                        sys.strict_unmodelled(BASE + offset, true);
                    }
                    self.start(sys, erase_us(0, (self.cr >> 8) & 3));
                    self.opt_programmed = self.optcr;
                    self.optcr |= 2;
                    self.publish_options(sys);
                }
                self.optlocked = v & 1 != 0;
            }
            _ => sys.strict_unmodelled(BASE + offset, true),
        }
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        if self.busy_until != 0 { Some(self.busy_until) } else { None }
    }

    fn reset_model(&mut self, sys: &System) {
        // ACR, CR (locked) and SR back to reset values; an operation in
        // progress ends (what an interrupted erase leaves in the array is
        // `Mcu::torn_erase`).
        let opt = self.opt_programmed;
        *self = Flash::new();
        self.optcr = opt;
        self.opt_programmed = opt;
        self.update_irq(sys);
        sys.p.f4.flash_pg.set(false);
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.finish(now, sys);
    }

    fn flash_store(&mut self, sys: &System, addr: u32, size: u32, v: u32, cells: &[std::cell::Cell<u8>]) {
        let now = crate::soc::Soc::now(sys);
        self.finish(now, sys);
        let error = if self.cr & 1 == 0 {
            // Not an unmodelled access, but always a firmware mistake.
            sys.strict_unmodelled(addr, true);
            PGSERR
        } else if self.protected(sector_of(addr)) {
            WRPERR
        } else if 1 << ((self.cr >> 8) & 3) != size {
            PGPERR
        } else if addr % 16 + size > 16 {
            PGAERR
        } else {
            0
        };
        if error != 0 {
            return self.error(sys, error);
        }
        // Programming only turns ones into zeros.
        for (k, c) in cells.iter().take(size as usize).enumerate() {
            c.set(c.get() & (v >> (8 * k)) as u8);
        }
        let n = &sys.p.st.flash_programmed;
        n.set(n.get() + 1);
        self.start(sys, PROGRAM_US);
    }
}
